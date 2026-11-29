package frc.robot.subsystems.roller;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.constants.MathConstants;
import frc.joysticks.SmartJoystick;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.utils.calibration.sysid.SysIdCalibrator;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;
import org.opencv.core.Mat;

public class VelocityRoller extends Roller {

	private final InputSignal<Rotation2d> velocitySignal;
	private final IRequest<Rotation2d> velocityRequest;
	private final VelocityRollerCommandsBuilder commandsBuilder;

	private Rotation2d acceleration = Rotation2d.kZero;
	private Rotation2d previousVelocity = Rotation2d.kZero;

	public VelocityRoller(
		String logPath,
		ControllableMotor motor,
		InputSignal<Double> voltageSignal,
		InputSignal<Double> currentSignal,
		InputSignal<Rotation2d> positionSignal,
		InputSignal<Rotation2d> velocitySignal,
		IRequest<Double> voltageRequest,
		IRequest<Rotation2d> velocityRequest
	) {
		super(logPath, motor, voltageSignal, currentSignal, positionSignal, velocitySignal, voltageRequest);
		this.velocitySignal = velocitySignal;
		this.velocityRequest = velocityRequest;
		this.commandsBuilder = new VelocityRollerCommandsBuilder(this);
		setDefaultCommand(commandsBuilder.stop());
	}

	@Override
	public VelocityRollerCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public Rotation2d getVelocity() {
		return velocitySignal.getLatestValue();
	}

	public void setVelocity(Rotation2d targetVelocity) {
		motor.applyRequest(velocityRequest.withSetPoint(targetVelocity));
	}

	public Rotation2d getAcceleration() {
		return acceleration;
	}

	@Override
	public void stop() {
		super.stop();
		velocityRequest.withSetPoint(Rotation2d.kZero);
	}

	@Override
	public void update() {
		super.update();
		Logger.recordOutput(getLogPath() + "/TargetVelocity", velocityRequest.getSetPoint());

		double dt = TimeUtil.getLatestCycleTimeSeconds();

		double previousVelocityRotations = previousVelocity.getRotations();
		Rotation2d dv = Rotation2d.fromRotations(velocitySignal.getLatestValue().getRotations() - previousVelocityRotations);

		if (dt > 0) {
			acceleration = Rotation2d.fromRotations(dv.getRotations() / dt);
		}

		Logger.recordOutput(getLogPath() + "/dv", dv);
		Logger.recordOutput(getLogPath() + "/acceleration", acceleration.getRotations());

		previousVelocity = velocitySignal.getLatestValue();
		motor.updateInputs(velocitySignal);
	}

}
