package frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler;

import edu.wpi.first.math.geometry.Rotation2d;

public enum PivotState {

	CALIBRATION(Rotation2d.fromDegrees(Double.NaN)),
	CLOSED(Rotation2d.fromDegrees(97)),
	SLOW_CLOSE(Rotation2d.fromDegrees(85)),
	INTAKE(Rotation2d.fromDegrees(32)),
	OUTTAKE(Rotation2d.fromDegrees(32)),
	STAY_IN_PLACE(Rotation2d.fromDegrees(Double.NaN)),
	RESET(Rotation2d.fromDegrees(Double.NaN));

	private final Rotation2d position;

	PivotState(Rotation2d position) {
		this.position = position;
	}

	public Rotation2d getPosition() {
		return position;
	}

}
