package frc.robot.statemachine.subsystemstatehandlers.pivotstatehandler;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Robot;
import frc.robot.statemachine.StateHandler;
import frc.robot.statemachine.intakestatehandler.IntakeState;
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

	private boolean hasPivotBeenReset;
	private BooleanSupplier isOpenPivotHarder;

	public PivotStateHandler(String logPath, PivotState startingState, Arm pivot) {
		super(logPath, startingState);
		this.pivot = pivot;
		this.commandsBuilder = pivot.getCommandsBuilder();
		this.hasPivotBeenReset = Robot.ROBOT_TYPE.isSimulation();
		this.isOpenPivotHarder = () -> false;
	}

	@Override
	public void runByState(PivotState state) {
		CommandScheduler.getInstance().schedule(switch (state) {
			case CALIBRATION -> commandsBuilder.setTargetPosition(calibrationPosition::get);
			case CLOSED -> commandsBuilder.setTargetPosition(PivotState.CLOSED.getPosition());
			case SLOW_CLOSE -> slowClose();
			case INTAKE -> intake();
			case OUTTAKE -> outtake();
		});

		Logger.recordOutput(getLogPath() + "/IsOpenPivotHarder", isOpenPivotHarder.getAsBoolean());

		if (!hasPivotBeenReset() && pivot.getCurrent() > PivotConstants.CURRENT_THRESHOLD_TO_RESET_POSITION) {
			hasPivotBeenReset = true;
		}

		if (PivotConstants.MAXIMUM_POSITION.getRadians() < pivot.getPosition().getRadians() && !hasPivotBeenReset()) {
			pivot.setPosition(PivotConstants.MAXIMUM_POSITION);
		}
		Logger.recordOutput(getLogPath() + "/HasPivotBeenReset", hasPivotBeenReset());
	}

	public void setIsOpenPivotHarder(BooleanSupplier isOpenPivotHarder) {
		this.isOpenPivotHarder = isOpenPivotHarder;
	}

	public boolean hasPivotBeenReset() {
		return hasPivotBeenReset;
	}

	private Command slowClose() {
		return commandsBuilder.setVoltage(PivotConstants.SLOW_CLOSE_VOLTAGE)
			.until(() -> pivot.isPastPosition(PivotState.SLOW_CLOSE.getPosition()));
	}

	private Command intake() {
		return new SequentialCommandGroup(
			pivot.getCommandsBuilder()
				.setTargetPosition(IntakeState.INTAKE.getPivotPosition())
				.until(() -> pivot.isAtPosition(IntakeState.INTAKE.getPivotPosition(), PivotConstants.POSITION_TOLERANCE_TO_START_REST)),
			pivot.getCommandsBuilder()
				.setCurrentWithoutLimit(() -> isOpenPivotHarder.getAsBoolean() ? PivotConstants.HARD_OPEN : PivotConstants.REST_CURRENT)
		);
	}

	private Command outtake() {
		return new SequentialCommandGroup(
			pivot.getCommandsBuilder()
				.setTargetPosition(IntakeState.OUTTAKE.getPivotPosition())
				.until(() -> pivot.isAtPosition(IntakeState.OUTTAKE.getPivotPosition(), PivotConstants.POSITION_TOLERANCE_TO_START_REST)),
			pivot.getCommandsBuilder().setCurrentWithoutLimit(PivotConstants.REST_CURRENT)
		);
	}

}
