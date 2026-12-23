package frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Robot;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmCommandsBuilder;
import frc.robot.subsystems.constants.pivot.PivotConstants;
import frc.utils.LoggedNetworkRotation2d;
import org.littletonrobotics.junction.Logger;

import java.util.function.BooleanSupplier;

public class PivotStateHandler extends StateHandler<PivotState> {

	private final Arm pivot;
	private final ArmCommandsBuilder commandsBuilder;
	private final LoggedNetworkRotation2d calibrationPosition = new LoggedNetworkRotation2d("Tunable/PivotPosition", new Rotation2d());

	private boolean hasBeenReset;
	private BooleanSupplier shouldOpenPivotHarder;
	private boolean isPastSlowClosePosition;

	public PivotStateHandler(String logPath, PivotState startingState, Arm pivot) {
		super(logPath, startingState);
		this.pivot = pivot;
		this.commandsBuilder = pivot.getCommandsBuilder();
		this.hasBeenReset = Robot.ROBOT_TYPE.isSimulation();
		this.shouldOpenPivotHarder = () -> false;
		this.isPastSlowClosePosition = false;
	}

	@Override
	public void runByState(PivotState state) {
		if (state != getCurrentState()) {
			CommandScheduler.getInstance().schedule(switch (state) {
				case CALIBRATION -> commandsBuilder.setTargetPosition(calibrationPosition::get);
				case CLOSED -> commandsBuilder.setTargetPosition(PivotState.CLOSED.getPosition());
				case SLOW_CLOSE -> slowClose();
				case INTAKE -> intake();
				case OUTTAKE -> outtake();
				case STAY_IN_PLACE -> commandsBuilder.stayInPlace();
				case RESET -> commandsBuilder.setVoltageWithoutLimit(PivotConstants.PIVOT_RESET_VOLTAGE, this::hasBeenReset);
			});
		}

		Logger.recordOutput(getLogPath() + "/shouldOpenPivotHarder", shouldOpenPivotHarder.getAsBoolean());

		if (!hasBeenReset() && pivot.getCurrent() > PivotConstants.CURRENT_THRESHOLD_TO_RESET_POSITION) {
			hasBeenReset = true;
		}

		if (PivotConstants.MAXIMUM_POSITION.getRadians() < pivot.getPosition().getRadians() && !hasBeenReset()) {
			pivot.setPosition(PivotConstants.MAXIMUM_POSITION);
		}
		Logger.recordOutput(getLogPath() + "/HasPivotBeenReset", hasBeenReset());

		isPastSlowClosePosition = pivot.isPastPosition(PivotState.SLOW_CLOSE.getPosition());
	}

	public void setShouldOpenPivotHarder(BooleanSupplier shouldOpenPivotHarder) {
		this.shouldOpenPivotHarder = shouldOpenPivotHarder;
	}

	public boolean hasBeenReset() {
		return hasBeenReset;
	}

	public boolean isPastSlowClosePosition() {
		return isPastSlowClosePosition;
	}

	private Command slowClose() {
		return commandsBuilder.setVoltage(PivotConstants.SLOW_CLOSE_VOLTAGE).until(() -> isPastSlowClosePosition);
	}

	private Command intake() {
		return new SequentialCommandGroup(
			pivot.getCommandsBuilder()
				.setTargetPosition(PivotState.INTAKE.getPosition())
				.until(() -> pivot.isAtPosition(PivotState.INTAKE.getPosition(), PivotConstants.POSITION_TOLERANCE_TO_START_REST)),
			pivot.getCommandsBuilder()
				.setCurrentWithoutLimit(() -> shouldOpenPivotHarder.getAsBoolean() ? PivotConstants.HARD_OPEN : PivotConstants.REST_CURRENT)
		);
	}

	private Command outtake() {
		return new SequentialCommandGroup(
			pivot.getCommandsBuilder()
				.setTargetPosition(PivotState.OUTTAKE.getPosition())
				.until(() -> pivot.isAtPosition(PivotState.OUTTAKE.getPosition(), PivotConstants.POSITION_TOLERANCE_TO_START_REST)),
			pivot.getCommandsBuilder().setCurrentWithoutLimit(PivotConstants.REST_CURRENT)
		);
	}

}
