package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.poseestimator.OdometryData;
import frc.robot.subsystems.swerve.module.Modules;
import frc.utils.TimedValue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

class OdometrySampleAligner {

	private static final double TIMESTAMP_MATCH_TOLERANCE_SECONDS = 0.001;
	private static final double DEDUPLICATE_TIMESTAMP_TOLERANCE_SECONDS = 1e-6;
	private static final double MAX_ACCELERATION_INTERPOLATION_GAP_SECONDS = 0.050;
	private static final OdometryData[] EMPTY_ODOMETRY_DATA = new OdometryData[0];

	private double lastWheelTimestampSeconds;
	private double lastXAccelerationTimestampSeconds;
	private double lastXAccelerationG;
	private double lastYAccelerationTimestampSeconds;
	private double lastYAccelerationG;
	private double lastEmittedAccelerationTimestampSeconds;
	private OdometryData[] currentCycleOdometryData;

	OdometrySampleAligner() {
		this.lastWheelTimestampSeconds = Double.NEGATIVE_INFINITY;
		this.lastXAccelerationTimestampSeconds = Double.NEGATIVE_INFINITY;
		this.lastXAccelerationG = 0.0;
		this.lastYAccelerationTimestampSeconds = Double.NEGATIVE_INFINITY;
		this.lastYAccelerationG = 0.0;
		this.lastEmittedAccelerationTimestampSeconds = Double.NEGATIVE_INFINITY;
		this.currentCycleOdometryData = EMPTY_ODOMETRY_DATA;
	}

	OdometryData[] update(Modules modules, IMUSignals imuSignals, boolean isEmptyIMU) {
		int rawWheelCount = modules.getNumberOfOdometrySamples();
		if (rawWheelCount <= 0) {
			currentCycleOdometryData = EMPTY_ODOMETRY_DATA;
			return currentCycleOdometryData;
		}

		int[] freshWheelIndices = collectMonotonicWheelIndices(modules, rawWheelCount);
		if (freshWheelIndices.length == 0) {
			currentCycleOdometryData = EMPTY_ODOMETRY_DATA;
			return currentCycleOdometryData;
		}

		SwerveModuleState[] currentStates = modules.getCurrentStates();
		Rotation2d[] rollValues = isEmptyIMU ? null : imuSignals.rollSignal().asArray();
		double[] rollTimestamps = isEmptyIMU ? null : imuSignals.rollSignal().getTimestamps();
		Rotation2d[] pitchValues = isEmptyIMU ? null : imuSignals.pitchSignal().asArray();
		double[] pitchTimestamps = isEmptyIMU ? null : imuSignals.pitchSignal().getTimestamps();
		Rotation2d[] yawValues = isEmptyIMU ? null : imuSignals.yawSignal().asArray();
		double[] yawTimestamps = isEmptyIMU ? null : imuSignals.yawSignal().getTimestamps();

		List<TimedValue<Translation2d>> alignedAccelerations = isEmptyIMU
			? Collections.emptyList()
			: alignXYAccelerations(imuSignals.xAccelerationGSignal(), imuSignals.yAccelerationGSignal(), freshWheelIndices.length);

		OdometryData[] result = new OdometryData[freshWheelIndices.length];
		for (int k = 0; k < freshWheelIndices.length; k++) {
			int wheelIndex = freshWheelIndices[k];
			double sampleTimestampSeconds = modules.getOdometryTimestampSeconds(wheelIndex);
			Optional<Rotation3d> orientation = isEmptyIMU
				? Optional.empty()
				: matchOrientationAtTimestamp(
					sampleTimestampSeconds,
					rollValues,
					rollTimestamps,
					pitchValues,
					pitchTimestamps,
					yawValues,
					yawTimestamps
				);
			Optional<TimedValue<Translation2d>> timedAcceleration = k < alignedAccelerations.size()
				? Optional.of(alignedAccelerations.get(k))
				: Optional.empty();

			result[k] = OdometryData.withTimedAcceleration(
				sampleTimestampSeconds,
				modules.getWheelPositions(wheelIndex),
				currentStates,
				orientation,
				timedAcceleration
			);
		}

		lastWheelTimestampSeconds = modules.getOdometryTimestampSeconds(freshWheelIndices[freshWheelIndices.length - 1]);
		currentCycleOdometryData = result;
		return currentCycleOdometryData;
	}

	OdometryData[] getCurrentCycleOdometryData() {
		return currentCycleOdometryData;
	}

	private int[] collectMonotonicWheelIndices(Modules modules, int rawWheelCount) {
		int[] buffer = new int[rawWheelCount];
		int count = 0;
		double runningTimestampSeconds = lastWheelTimestampSeconds;
		for (int i = 0; i < rawWheelCount; i++) {
			double timestampSeconds = modules.getOdometryTimestampSeconds(i);
			if (Double.isFinite(timestampSeconds) && timestampSeconds > runningTimestampSeconds) {
				buffer[count++] = i;
				runningTimestampSeconds = timestampSeconds;
			}
		}
		int[] trimmed = new int[count];
		System.arraycopy(buffer, 0, trimmed, 0, count);
		return trimmed;
	}

	private Optional<Rotation3d> matchOrientationAtTimestamp(
		double targetTimestampSeconds,
		Rotation2d[] rollValues,
		double[] rollTimestamps,
		Rotation2d[] pitchValues,
		double[] pitchTimestamps,
		Rotation2d[] yawValues,
		double[] yawTimestamps
	) {
		Optional<Rotation2d> matchedYaw = findNearestAngleWithinTolerance(yawValues, yawTimestamps, targetTimestampSeconds);
		if (matchedYaw.isEmpty()) {
			return Optional.empty();
		}
		Rotation2d roll = findNearestAngleWithinTolerance(rollValues, rollTimestamps, targetTimestampSeconds).orElse(Rotation2d.kZero);
		Rotation2d pitch = findNearestAngleWithinTolerance(pitchValues, pitchTimestamps, targetTimestampSeconds).orElse(Rotation2d.kZero);
		return Optional.of(new Rotation3d(roll.getRadians(), pitch.getRadians(), matchedYaw.get().getRadians()));
	}

	private Optional<Rotation2d> findNearestAngleWithinTolerance(
		Rotation2d[] values,
		double[] timestampsSeconds,
		double targetTimestampSeconds
	) {
		if (values == null || timestampsSeconds == null) {
			return Optional.empty();
		}
		int limit = Math.min(values.length, timestampsSeconds.length);
		int bestIndex = -1;
		double bestDeltaSeconds = TIMESTAMP_MATCH_TOLERANCE_SECONDS;
		for (int i = 0; i < limit; i++) {
			double deltaSeconds = Math.abs(timestampsSeconds[i] - targetTimestampSeconds);
			if (deltaSeconds <= bestDeltaSeconds) {
				bestDeltaSeconds = deltaSeconds;
				bestIndex = i;
			}
		}
		return bestIndex >= 0 ? Optional.of(values[bestIndex]) : Optional.empty();
	}

	private record AxisSupport(double[] timestampsSeconds, double[] values, double[] freshTimestampsSeconds) {}

	private List<TimedValue<Translation2d>> alignXYAccelerations(
		InputSignal<Double> xSignal,
		InputSignal<Double> ySignal,
		int maxOutputSamples
	) {
		AxisSupport xSupport = extractAxisSupport(xSignal, lastXAccelerationTimestampSeconds, lastXAccelerationG);
		AxisSupport ySupport = extractAxisSupport(ySignal, lastYAccelerationTimestampSeconds, lastYAccelerationG);

		if (xSupport.freshTimestampsSeconds().length > 0) {
			int lastIdx = xSupport.timestampsSeconds().length - 1;
			lastXAccelerationTimestampSeconds = xSupport.timestampsSeconds()[lastIdx];
			lastXAccelerationG = xSupport.values()[lastIdx];
		}
		if (ySupport.freshTimestampsSeconds().length > 0) {
			int lastIdx = ySupport.timestampsSeconds().length - 1;
			lastYAccelerationTimestampSeconds = ySupport.timestampsSeconds()[lastIdx];
			lastYAccelerationG = ySupport.values()[lastIdx];
		}

		if (xSupport.freshTimestampsSeconds().length == 0 || ySupport.freshTimestampsSeconds().length == 0) {
			return Collections.emptyList();
		}

		double overlapStartSeconds = Math.max(xSupport.timestampsSeconds()[0], ySupport.timestampsSeconds()[0]);
		double overlapEndSeconds = Math.min(
			xSupport.timestampsSeconds()[xSupport.timestampsSeconds().length - 1],
			ySupport.timestampsSeconds()[ySupport.timestampsSeconds().length - 1]
		);
		if (overlapStartSeconds > overlapEndSeconds) {
			return Collections.emptyList();
		}

		double[] candidateTimestamps = selectCandidateTimestamps(
			xSupport.freshTimestampsSeconds(),
			ySupport.freshTimestampsSeconds(),
			overlapStartSeconds,
			overlapEndSeconds
		);
		if (candidateTimestamps.length == 0) {
			return Collections.emptyList();
		}

		List<TimedValue<Translation2d>> aligned = new ArrayList<>(candidateTimestamps.length);
		for (double timestampSeconds : candidateTimestamps) {
			if (timestampSeconds <= lastEmittedAccelerationTimestampSeconds + DEDUPLICATE_TIMESTAMP_TOLERANCE_SECONDS) {
				continue;
			}
			double interpolatedX = interpolateWithinBounds(xSupport.timestampsSeconds(), xSupport.values(), timestampSeconds);
			double interpolatedY = interpolateWithinBounds(ySupport.timestampsSeconds(), ySupport.values(), timestampSeconds);
			aligned.add(new TimedValue<>(new Translation2d(interpolatedX, interpolatedY), timestampSeconds));
			lastEmittedAccelerationTimestampSeconds = timestampSeconds;
		}

		if (aligned.size() > maxOutputSamples) {
			return aligned.subList(aligned.size() - maxOutputSamples, aligned.size());
		}
		return aligned;
	}

	private AxisSupport extractAxisSupport(InputSignal<Double> signal, double previousTimestampSeconds, double previousValue) {
		Double[] boxedValues = signal.asArray();
		double[] timestamps = signal.getTimestamps();
		int limit = Math.min(boxedValues.length, timestamps.length);

		double[] freshTimestampsBuffer = new double[limit];
		double[] freshValuesBuffer = new double[limit];
		int freshCount = 0;
		double runningTimestampSeconds = previousTimestampSeconds;

		for (int i = 0; i < limit; i++) {
			Double value = boxedValues[i];
			double timestampSeconds = timestamps[i];
			if (value != null && Double.isFinite(value) && Double.isFinite(timestampSeconds) && timestampSeconds > runningTimestampSeconds) {
				freshTimestampsBuffer[freshCount] = timestampSeconds;
				freshValuesBuffer[freshCount] = value;
				freshCount++;
				runningTimestampSeconds = timestampSeconds;
			}
		}

		double[] freshTimestamps = Arrays.copyOf(freshTimestampsBuffer, freshCount);
		if (freshCount == 0) {
			return new AxisSupport(new double[0], new double[0], freshTimestamps);
		}

		boolean includePreviousAnchor = Double.isFinite(previousTimestampSeconds)
			&& (freshTimestamps[0] - previousTimestampSeconds) <= MAX_ACCELERATION_INTERPOLATION_GAP_SECONDS;
		int supportLength = freshCount + (includePreviousAnchor ? 1 : 0);
		double[] supportTimestamps = new double[supportLength];
		double[] supportValues = new double[supportLength];
		int offset = 0;
		if (includePreviousAnchor) {
			supportTimestamps[0] = previousTimestampSeconds;
			supportValues[0] = previousValue;
			offset = 1;
		}
		System.arraycopy(freshTimestampsBuffer, 0, supportTimestamps, offset, freshCount);
		System.arraycopy(freshValuesBuffer, 0, supportValues, offset, freshCount);
		return new AxisSupport(supportTimestamps, supportValues, freshTimestamps);
	}

	private double[] selectCandidateTimestamps(
		double[] xFreshTimestamps,
		double[] yFreshTimestamps,
		double overlapStartSeconds,
		double overlapEndSeconds
	) {
		double[] fromX = filterWithinBounds(xFreshTimestamps, overlapStartSeconds, overlapEndSeconds);
		if (fromX.length > 0) {
			return fromX;
		}
		return filterWithinBounds(yFreshTimestamps, overlapStartSeconds, overlapEndSeconds);
	}

	private double[] filterWithinBounds(double[] timestampsSeconds, double minSeconds, double maxSeconds) {
		double[] buffer = new double[timestampsSeconds.length];
		int count = 0;
		for (double timestampSeconds : timestampsSeconds) {
			if (
				timestampSeconds >= minSeconds - DEDUPLICATE_TIMESTAMP_TOLERANCE_SECONDS
					&& timestampSeconds <= maxSeconds + DEDUPLICATE_TIMESTAMP_TOLERANCE_SECONDS
			) {
				buffer[count++] = Math.min(maxSeconds, Math.max(minSeconds, timestampSeconds));
			}
		}
		return Arrays.copyOf(buffer, count);
	}

	private double interpolateWithinBounds(double[] supportTimestamps, double[] supportValues, double targetTimestampSeconds) {
		if (supportTimestamps.length == 1 || targetTimestampSeconds <= supportTimestamps[0]) {
			return supportValues[0];
		}
		int lastIdx = supportTimestamps.length - 1;
		if (targetTimestampSeconds >= supportTimestamps[lastIdx]) {
			return supportValues[lastIdx];
		}
		for (int i = 0; i < lastIdx; i++) {
			double t0 = supportTimestamps[i];
			double t1 = supportTimestamps[i + 1];
			if (targetTimestampSeconds >= t0 && targetTimestampSeconds <= t1) {
				double span = t1 - t0;
				if (span <= DEDUPLICATE_TIMESTAMP_TOLERANCE_SECONDS) {
					return supportValues[i + 1];
				}
				double ratio = (targetTimestampSeconds - t0) / span;
				return supportValues[i] + ratio * (supportValues[i + 1] - supportValues[i]);
			}
		}
		return supportValues[lastIdx];
	}

}
