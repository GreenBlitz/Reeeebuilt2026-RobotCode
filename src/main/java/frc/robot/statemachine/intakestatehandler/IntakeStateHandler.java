package frc.robot.statemachine.intakestatehandler;

import edu.wpi.first.wpilibj2.command.*;
import frc.robot.statemachine.StateHandler;
import frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler.IntakeRollersState;
import frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler.IntakeRollersStateHandler;
import frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler.PivotState;
import frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler.PivotStateHandler;
import frc.utils.driverstation.DriverStationUtil;
import java.util.function.BooleanSupplier;

public class IntakeStateHandler extends StateHandler<IntakeState> {

	private final PivotStateHandler pivotStateHandler;
	private final IntakeRollersStateHandler intakeRollersStateHandler;

	public IntakeStateHandler(
		PivotStateHandler pivotStateHandler,
		IntakeRollersStateHandler intakeRollersStateHandler,
		String logPath,
		IntakeState startingState
	) {
		super(logPath, startingState);
		this.pivotStateHandler = pivotStateHandler;
		this.intakeRollersStateHandler = intakeRollersStateHandler;
	}

	@Override
	public void runByState(IntakeState state) {
		switch (state) {
			case CALIBRATION -> {
				pivotStateHandler.setState(PivotState.CALIBRATION);
				intakeRollersStateHandler.setState(IntakeRollersState.CALIBRATION);
			}
			case STAY_IN_PLACE -> {
				pivotStateHandler.setState(PivotState.STAY_IN_PLACE);
				intakeRollersStateHandler.setState(IntakeRollersState.STOP);
			}
			case INTAKE -> {
				pivotStateHandler.setState(PivotState.INTAKE);
				intakeRollersStateHandler.setState(IntakeRollersState.INTAKE);
			}
			case OUTTAKE -> {
				pivotStateHandler.setState(PivotState.OUTTAKE);
				intakeRollersStateHandler.setState(IntakeRollersState.OUTTAKE);
			}
			case RESET_PIVOT -> pivotStateHandler.setState(PivotState.RESET);
			case CLOSED -> {
				pivotStateHandler.setState(PivotState.CLOSED);
				intakeRollersStateHandler.setState(IntakeRollersState.CLOSED);
			}
			case SLOW_CLOSE -> CommandScheduler.getInstance().schedule(slowClose());
		}
	}

	public void setIntakeButtonsSuppliers(BooleanSupplier openPivotLocked) {
		pivotStateHandler.setIsOpenPivotHarder(() -> openPivotLocked.getAsBoolean() || DriverStationUtil.isAutonomous());
	}

	public void toggleState() {
		setState(getCurrentState() == IntakeState.INTAKE ? IntakeState.CLOSED : IntakeState.INTAKE);
	}

	public Command slowClose() {
		return new ParallelDeadlineGroup(
			new RunCommand(() -> pivotStateHandler.setState(PivotState.SLOW_CLOSE)).until(pivotStateHandler::isPastSlowClosePosition),
			new RunCommand(() -> intakeRollersStateHandler.setState(IntakeRollersState.CLOSED))
		);
	}

	public void periodic() {}
}
