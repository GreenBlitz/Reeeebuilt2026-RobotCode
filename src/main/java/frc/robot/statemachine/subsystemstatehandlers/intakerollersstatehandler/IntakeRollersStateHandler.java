package frc.robot.statemachine.subsystemstatehandlers.intakerollersstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.roller.RollerCommandsBuilder;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class IntakeRollersStateHandler extends StateHandler<IntakeRollersState> {

	private final RollerCommandsBuilder commandsBuilder;
	private final LoggedNetworkNumber calibrationPower = new LoggedNetworkNumber("Tunable/IntakeRollerPower");

	public IntakeRollersStateHandler(String logPath, IntakeRollersState startingState, RollerCommandsBuilder commandsBuilder) {
		super(logPath, startingState);
		this.commandsBuilder = commandsBuilder;
	}

	@Override
	public void runByState(IntakeRollersState state) {
		if (state!= getCurrentState()) {
			CommandScheduler.getInstance().schedule(switch (state) {
				case CALIBRATION -> commandsBuilder.setPower(calibrationPower::get);
				case STOP -> commandsBuilder.stop();
				case INTAKE -> commandsBuilder.setPower(IntakeRollersState.INTAKE.getPower());
				case OUTTAKE -> commandsBuilder.setPower(IntakeRollersState.OUTTAKE.getPower());
				case CLOSED -> commandsBuilder.setPower(IntakeRollersState.CLOSED.getPower());
			});
		}
	}

}
