package frc.robot.statemachine.intakestatehandler;

import edu.wpi.first.wpilibj2.command.*;
import frc.robot.statemachine.StateHandler;
import frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler.IntakeRollersState;
import frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler.IntakeRollersStateHandler;
import frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler.PivotState;
import frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler.PivotStateHandler;
import frc.robot.subsystems.constants.pivot.PivotConstants;
import frc.utils.driverstation.DriverStationUtil;
import java.util.Set;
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
			case RESET_PIVOT -> {
				pivotStateHandler.setState(PivotState.RESET);
			}
			case CLOSED -> {
				pivotStateHandler.setState(PivotState.CLOSED);
				intakeRollersStateHandler.setState(IntakeRollersState.CLOSED);
			}
			case SLOW_CLOSE -> slowClose();
		}
	}

	public void setIntakeButtonsSuppliers(BooleanSupplier openPivotLocked) {
		this.isOpenPivotHarder = () -> openPivotLocked.getAsBoolean() || DriverStationUtil.isAutonomous();
	}

	public Command toggleState() {
		return new InstantCommand(
			() -> CommandScheduler.getInstance()
				.schedule(
					new DeferredCommand(
						() -> new ConditionalCommand(
							setState(IntakeState.INTAKE),
							setState(IntakeState.CLOSED),
							() -> getCurrentState() != IntakeState.INTAKE
						),
						Set.of(pivotStateHandler, intakeRollersStateHandler)
					)
				)
		);
	}

	public Command slowClose() {
		return new ParallelDeadlineGroup(
			pivotStateHandler.getCommandsBuilder()
				.setVoltage(PivotConstants.SLOW_CLOSE_VOLTAGE)
				.until(() -> pivotStateHandler.isPastPosition(PivotConstants.PIVOT_POSITION_FOR_SLOW_CLOSE)),
			intakeRollersStateHandler.getCommandsBuilder().setPower(IntakeState.SLOW_CLOSE.getIntakePower())

		);
	}

	public void periodic() {}


}
