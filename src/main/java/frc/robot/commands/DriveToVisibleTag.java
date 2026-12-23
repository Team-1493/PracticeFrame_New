package frc.robot.commands;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

/** Lock the largest front-camera tag when scheduled. */
public class DriveToVisibleTag extends DriveToPose {
    public DriveToVisibleTag(CommandSwerveDrivetrain drivetrain,
                             PhotonVisionSubsystem vision, double distanceMeters) {
        super(drivetrain, () -> DriveToTag.goalForTag(
            vision.getLargestFrontTagID(), distanceMeters));
    }

    public DriveToVisibleTag(CommandSwerveDrivetrain drivetrain, PhotonVisionSubsystem vision,
                             double distanceMeters, LaserAlignmentConfig laser) {
        super(drivetrain, () -> DriveToTag.goalForTag(
            vision.getLargestFrontTagID(), distanceMeters), laser);
    }
}
