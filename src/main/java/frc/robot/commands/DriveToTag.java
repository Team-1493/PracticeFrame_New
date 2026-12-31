package frc.robot.commands;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

/** Approach a known field tag, even when it is outside the camera view. */
public class DriveToTag extends DriveToPose {
    public DriveToTag(CommandSwerveDrivetrain drivetrain, int tagId, double distanceMeters) {
        this(drivetrain, tagId, distanceMeters, null);
    }

    /** distanceMeters is from the tag to the robot center. The laser config uses the sensor gap. */
    public DriveToTag(CommandSwerveDrivetrain drivetrain, int tagId, double distanceMeters,
                      LaserAlignmentConfig laser) {
        super(drivetrain, () -> goalForTag(tagId, distanceMeters), Approach.ALIGNED, laser);
    }

    static Optional<Pose2d> goalForTag(int tagId, double distanceMeters) {
        if (!Double.isFinite(distanceMeters) || distanceMeters < 0) return Optional.empty();

        // Tag-local +X points out of the face. Turn back toward the tag.
        var offset = new Transform2d(distanceMeters, 0, Rotation2d.kPi);
        return PhotonVisionSubsystem.kTagLayout.getTagPose(tagId)
            .map(tag -> tag.toPose2d().transformBy(offset));
    }
}
