package frc.robot.subsystems.constants.flywheel;


import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.IDs;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.RobotType;
import frc.robot.subsystems.flywheel.KrakenX60FlyWheelBuilder;
import frc.robot.subsystems.roller.TalonFXRollerBuilder;
import frc.robot.subsystems.roller.VelocityRoller;

public class FlywheelConstants {

	public static final String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/FlyWheel";

	public final static boolean IS_MASTER_INVERTED = true;
	public final static boolean IS_FOLLOWER_INVERTED = false;

	public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();

	static {
		FEEDBACK_CONFIGS.SensorToMechanismRatio = 0.6428;
		public static final double SENSOR_TO_MECHANISM_RATIO_MASTER = 0.6428;
		public static final double SENSOR_TO_MECHANISM_RATIO_FOLLOWER = 0.6428;

		configuration.Slot0.kP = FlywheelConstants.kP;
		configuration.Slot0.kI = FlywheelConstants.kI;
		configuration.Slot0.kD = FlywheelConstants.kD;
		configuration.Slot0.kV = FlywheelConstants.kV;
		configuration.Slot0.kA = FlywheelConstants.kA;
		configuration.Slot0.kS = FlywheelConstants.kS;

			configuration.Slot0.kP = FlywheelConstants.kP_SIM;
			configuration.Slot0.kI = FlywheelConstants.kI_SIM;
			configuration.Slot0.kD = FlywheelConstants.kD_SIM;
			configuration.Slot0.kV = FlywheelConstants.kV_SIM;
			configuration.Slot0.kA = FlywheelConstants.kA_SIM;
			configuration.Slot0.kS = FlywheelConstants.kS_SIM;
		}


	}

	TalonFXConfiguration configuration = new TalonFXConfiguration();

	configuration.MotorOutput.Inverted = FlywheelConstants.IS_MASTER_INVERTED;
	configuration.Feedback.SensorToMechanismRatio = FlywheelConstants.SENSOR_TO_MECHANISM_RATIO_MASTER;

	configuration.CurrentLimits.StatorCurrentLimit = FlywheelConstants.CURRENT_LIMIT;
	configuration.CurrentLimits.StatorCurrentLimitEnable = true;
	configuration.CurrentLimits.SupplyCurrentLimit = FlywheelConstants.CURRENT_LIMIT;
	configuration.CurrentLimits.SupplyCurrentLimitEnable = true;

	configuration.MotionMagic.MotionMagicAcceleration = FlywheelConstants.MAX_ACCELERATION.getRotations();

		if (Robot.ROBOT_TYPE.equals(RobotType.REAL)) {
		configuration.Slot0.kP = FlywheelConstants.kP;
		configuration.Slot0.kI = FlywheelConstants.kI;
		configuration.Slot0.kD = FlywheelConstants.kD;
		configuration.Slot0.kV = FlywheelConstants.kV;
		configuration.Slot0.kA = FlywheelConstants.kA;
		configuration.Slot0.kS = FlywheelConstants.kS;
	} else {
		configuration.Slot0.kP = FlywheelConstants.kP_SIM;
		configuration.Slot0.kI = FlywheelConstants.kI_SIM;
		configuration.Slot0.kD = FlywheelConstants.kD_SIM;
		configuration.Slot0.kV = FlywheelConstants.kV_SIM;
		configuration.Slot0.kA = FlywheelConstants.kA_SIM;
		configuration.Slot0.kS = FlywheelConstants.kS_SIM;
	}
	public static final double kP = 0.3;
	public static final double kI = 0;
	public static final double kD = 0;
	public static final double kV = 0.0735;
	public static final double kS = 0.24;
	public static final double kA = 0.012081;

	public static final double kP_SIM = 0.4;
	public static final double kI_SIM = 0;
	public static final double kD_SIM = 0;
	public static final double kS_SIM = 0.0;
	public static final double kV_SIM = 0.1385;
	public static final double kA_SIM = 0;

	public static final double MOMENT_OF_INERTIA = 0.01;
	public static final int CURRENT_LIMIT = 80;

	public static final Rotation2d MAX_ACCELERATION = Rotation2d.fromRotations(350);

	public static final Rotation2d MIN_ERROR_TO_APPLY_BANG_BANG_CONTROL_RPS = Rotation2d.fromRotations(3);
	public static final double MAX_BANG_BANG_POWER = 0.65;

	public static final Rotation2d FLYWHEEL_ACCELERATION_THRESHOLD_FOR_SHOT = Rotation2d.fromRotations(-105);

	public static VelocityRoller createFlyWheel() {
		return TalonFXRollerBuilder.buildVelocityRoller(LOG_PATH, IDs.TalonFXIDs.FLYWHEEL);
	}

}
