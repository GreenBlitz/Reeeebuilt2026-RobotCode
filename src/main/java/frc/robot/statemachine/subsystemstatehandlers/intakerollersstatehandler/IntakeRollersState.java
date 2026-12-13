package frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler;

public enum IntakeRollersState {

	CALIBRATION(Double.NaN),
	STOP(Double.NaN),
	INTAKE(0.9),
	OUTTAKE(-0.9),
	INTAKE_CLOSED(0.3);

	private final double power;

	IntakeRollersState(double power) {
		this.power = power;
	}

	public double getPower() {
		return power;
	}

}
