package frc.robot.subsystems.roller;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;

import java.util.function.Supplier;

public class VelocityRollerCommandsBuilder extends RollerCommandsBuilder {

	private final VelocityRoller roller;

	public VelocityRollerCommandsBuilder(VelocityRoller roller) {
		super(roller);
		this.roller = roller;
	}

	public Command setVelocity(Rotation2d velocityRPS) {
		return roller.asSubsystemCommand(
			new RunCommand(() -> roller.setVelocity(velocityRPS)),
			"set velocity to " + velocityRPS.getRotations() + " rotations per second"
		);
	}

	public Command setVelocityAsSupplier(Supplier<Rotation2d> velocity) {
		return roller.asSubsystemCommand(
				new RunCommand(() -> roller.setVelocity(velocity.get())),
				"set velocity as supplier"
		);
	}


}
