package frc.robot.statemachine.intakestatehandler;

import frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler.IntakeRollersState;
import frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler.PivotState;

import java.util.Optional;

public enum IntakeState {

	CLOSED(Optional.of(PivotState.CLOSED), Optional.of(IntakeRollersState.CLOSED)),
	SLOW_CLOSE(Optional.of(PivotState.SLOW_CLOSE), Optional.of(IntakeRollersState.CLOSED)),
	INTAKE(Optional.of(PivotState.INTAKE), Optional.of(IntakeRollersState.INTAKE)),
	OUTTAKE(Optional.of(PivotState.OUTTAKE), Optional.of(IntakeRollersState.OUTTAKE)),
	RESET_PIVOT(Optional.of(PivotState.RESET), Optional.empty()),
	CALIBRATION(Optional.of(PivotState.CALIBRATION), Optional.of(IntakeRollersState.CALIBRATION)),
	STAY_IN_PLACE(Optional.of(PivotState.STAY_IN_PLACE), Optional.of(IntakeRollersState.STOP));

	private final Optional<PivotState> pivotState;
	private final Optional<IntakeRollersState> rollersState;

	IntakeState(Optional<PivotState> pivotState, Optional<IntakeRollersState> rollersState) {
		this.pivotState = pivotState;
		this.rollersState = rollersState;
	}

	public Optional<PivotState> getPivotState() {
		return pivotState;
	}

	public Optional<IntakeRollersState> getRollersState() {
		return rollersState;
	}

}
