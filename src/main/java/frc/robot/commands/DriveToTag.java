package frc.robot.commands;

import java.util.Optional;

import org.photonvision.targeting.PhotonTrackedTarget;

import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Acquire the largest visible AprilTag once, then approach using odometry. */
public class DriveToTag extends Command {

    private static final double MAX_SPEED = 2.0;
    private static final double MAX_OMEGA = 4.0;

    // Tag +X points out of the face.
    // Turn back toward the tag at one meter.
    private static final Transform3d TAG_TO_GOAL =
        new Transform3d(1, 0, 0, new Rotation3d(0, 0, Math.PI));

    private final CommandSwerveDrivetrain drivetrain;
    private final PhotonVisionSubsystem vision;

    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric();

    private static final double DISTANCE_TOLERANCE = 0.0254;

    // Translation controller - meters
    private final ProfiledPIDController translation =
        new ProfiledPIDController(
            3, 0, 0,
            new TrapezoidProfile.Constraints(MAX_SPEED, 4));

    // Rotation controller - radians
    private final ProfiledPIDController heading =
        new ProfiledPIDController(
            4, 0, 0.5,
            new TrapezoidProfile.Constraints(MAX_OMEGA, 3));

    private Pose2d goal;

    public DriveToTag(CommandSwerveDrivetrain drivetrain,
                      PhotonVisionSubsystem camera) {

        this.drivetrain = drivetrain;
        this.vision = camera;

        translation.setTolerance(DISTANCE_TOLERANCE);

        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(Math.toRadians(1));

        addRequirements(drivetrain, camera);
    }

    @Override
    public void initialize() {
        goal = null;
        stop();
    }

    @Override
    public void execute() {

        var pose = drivetrain.getState().Pose;

        // Acquire the largest visible AprilTag.
        if (goal == null) {

            Optional<PhotonTrackedTarget> optionalTarget = vision.getFrontTarget();
            if (optionalTarget.isEmpty()) return;
            
            PhotonTrackedTarget target = optionalTarget.get();

            if (target == null
                    || target.getFiducialId() <= 0
                    || !(target.getBestCameraToTarget().getX() > 0)) {
                return;
            }

            // Calculate the goal pose in field coordinates.
            goal = new Pose3d(pose)
                .transformBy(vision.FRONT_TO_CAN)
                .transformBy(target.getBestCameraToTarget())
                .transformBy(TAG_TO_GOAL)
                .toPose2d();

            // Initialize translation controller.
            translation.reset(
                goal.getTranslation().getDistance(
                    pose.getTranslation()));

            translation.setGoal(0);

            // Initialize rotation controller.
            heading.reset(pose.getRotation().getRadians());
            heading.setGoal(goal.getRotation().getRadians());
        }

        // Calculate the vector from robot to goal.
        var error = goal.getTranslation()
            .minus(pose.getTranslation());

        double distance = error.getNorm();

        // Decreasing distance means positive speed toward the goal.
        double speed = MathUtil.clamp(
            -translation.calculate(distance),
            0,
            MAX_SPEED);

        // Normalize the error vector and apply commanded speed.
        // Prevent division by zero and stop within tolerance.
        double scale = distance > DISTANCE_TOLERANCE
            ? speed / distance
            : 0;

        // Calculate rotational velocity.
        double omega = heading.calculate(
            pose.getRotation().getRadians());

        // Convert field-relative velocities to robot-relative
        // velocities, independent of alliance perspective.
        var speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            error.getX() * scale,
            error.getY() * scale,
            MathUtil.clamp(omega, -MAX_OMEGA, MAX_OMEGA),
            pose.getRotation());

        // Send velocities to the drivetrain.
        drivetrain.setControl(
            drive.withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond));
    }

    @Override
    public boolean isFinished() {
        return goal != null
            && translation.atGoal()
            && heading.atGoal();
    }

    @Override
    public void end(boolean interrupted) {
        stop();
    }

    private void stop() {
        drivetrain.setControl(
            drive.withVelocityX(0)
                .withVelocityY(0)
                .withRotationalRate(0));
    }
}