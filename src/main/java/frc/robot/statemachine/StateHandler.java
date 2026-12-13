package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.RunCommand;
import org.littletonrobotics.junction.Logger;

public abstract class StateHandler<T extends Enum<T>> {

	private final String logPath;
	protected Command stateCommand;
	private T currentState;

	public StateHandler(String logPath, T startingState) {
		this.logPath = logPath;
		this.stateCommand = new RunCommand(() -> {
			runByState(getCurrentState());
			logCurrentState();
		});
		this.currentState = startingState;
		CommandScheduler.getInstance().schedule(stateCommand);
	}

	public String getLogPath() {
		return logPath;
	}

	public T getCurrentState() {
		return currentState;
	}

	public void setState(T state) {
		currentState = state;
	}

	private void logCurrentState() {
		Logger.recordOutput(getLogPath() + "/currentState", getCurrentState().name());
	}

	protected abstract void runByState(T state);

}
