package frc.robot.commands;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;

/** Wall approaches share DriveToPose's goal-relative precision controller. */
public class DriveToWall extends DriveToPose {
    /** Approach a nominal robot-center pose, then finish on the measured sensor gap. */
    public DriveToWall(CommandSwerveDrivetrain drivetrain, LaserCanSubsystem laser,
                       Pose2d goal, double targetMeters) {
        super(drivetrain, goal, alignment(laser, targetMeters));
    }

    /** Local alignment only. Hold the starting lateral position along the requested heading. */
    public DriveToWall(CommandSwerveDrivetrain drivetrain, LaserCanSubsystem laser,
                       double targetMeters, Rotation2d targetHeading) {
        super(drivetrain, () -> Optional.of(new Pose2d(
            drivetrain.getStateCopy().Pose.getTranslation(), targetHeading)),
            Approach.LASER_ONLY, alignment(laser, targetMeters));
    }

    private static LaserAlignmentConfig alignment(LaserCanSubsystem laser, double targetMeters) {
        return new LaserAlignmentConfig(laser, targetMeters, 0.25, 0.01, 0.5);
    }
}
