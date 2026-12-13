package frc.robot.statemachine.shooterstatehandler;

import frc.utils.angle2d.Angle2d;

import edu.wpi.first.math.geometry.Translation2d;

public record ShootingParams(
	Angle2d targetFlywheelVelocityRPS,
	Angle2d targetHoodPosition,
	Angle2d targetTurretPosition,
	Angle2d targetTurretVelocityRPS,
	Translation2d predictedTurretPoseWhenBallLands,
	Translation2d targetLandingPosition
) {}
