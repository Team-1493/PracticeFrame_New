package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

/**
 * Acquire the visible AprilTag ID from the front camera.
 *
 * Use the known AprilTag field layout to calculate
 * the desired robot position and orientation.
 *
 * Drive to the goal using two profiled PID controllers.
 *
 * Vision measurements and latency compensation are
 * handled by the drivetrain pose estimator.
 */
public class DriveToTag extends Command {

    // ==========================================
    // Motion constraints
    // ==========================================

    private static final double MAX_SPEED = 2.0;
    private static final double MAX_OMEGA = 4.0;

    // ==========================================
    // Position tolerances
    // ==========================================

    // One inch
    private static final double DISTANCE_TOLERANCE = 0.0254;

    // One degree
    private static final double HEADING_TOLERANCE =
        Math.toRadians(1);

    // ==========================================
    // Completion requirements
    // ==========================================

    // Time that all completion conditions
    // must remain satisfied.
    private static final double SETTLE_SECONDS = 0.15;

    // Maximum translational velocity in m/s
    private static final double SETTLE_SPEED = 0.10;

    // Maximum rotational velocity in rad/s
    private static final double SETTLE_OMEGA =
        Math.toRadians(5);

    // ==========================================
    // Goal transformation
    // ==========================================

    // Tag +X points outward from the tag face.
    // Stop one meter from the tag and face it.

    private static final Transform3d TAG_TO_GOAL =
        new Transform3d(
            1, 0, 0,
            new Rotation3d(0, 0, Math.PI));

    // ==========================================
    // Subsystems
    // ==========================================

    private final CommandSwerveDrivetrain drivetrain;
    private final PhotonVisionSubsystem vision;

    private final SwerveRequest.RobotCentric drive =
        new SwerveRequest.RobotCentric();

    // ==========================================
    // Translation PID controller - meters
    // ==========================================

    private final ProfiledPIDController translation =
        new ProfiledPIDController(
            3, 0, 0,
            new TrapezoidProfile.Constraints(
                MAX_SPEED, 4));

    // ==========================================
    // Rotation PID controller - radians
    // ==========================================

    private final ProfiledPIDController heading =
        new ProfiledPIDController(
            4, 0, 0.5,
            new TrapezoidProfile.Constraints(
                MAX_OMEGA, 3));

    // ==========================================
    // Completion debouncer
    // ==========================================

    private final Debouncer settled =
        new Debouncer(
            SETTLE_SECONDS,
            Debouncer.DebounceType.kRising);

    // ==========================================
    // Command state
    // ==========================================

    private Pose2d goal;
    private boolean finished;

    // ==========================================
    // Constructor
    // ==========================================

    public DriveToTag(
            CommandSwerveDrivetrain drivetrain,
            PhotonVisionSubsystem vision) {

        this.drivetrain = drivetrain;
        this.vision = vision;

        translation.setTolerance(DISTANCE_TOLERANCE);

        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(HEADING_TOLERANCE);

        addRequirements(drivetrain, vision);
    }

    // ==========================================
    // Initialize
    // ==========================================

    @Override
    public void initialize() {

        goal = null;
        finished = false;

        // Reset the completion debouncer.
        settled.calculate(false);

        stop();
    }

    // ==========================================
    // Acquire target and calculate goal
    // ==========================================

    private void acquireGoal(Pose2d currentPose) {

        // Get the visible AprilTag ID.
        int tagId = vision.getFrontAprilTagID();

        // Retrieve the known tag pose from
        // the AprilTag field layout.
        var tagPose =
            PhotonVisionSubsystem.kTagLayout
                .getTagPose(tagId);

        // No visible target or unknown tag ID.
        if (tagPose.isEmpty()) {
            return;
        }

        // Calculate the desired robot pose
        // relative to the known tag pose.
        goal = tagPose.get()
            .transformBy(TAG_TO_GOAL)
            .toPose2d();

        // Reset translation controller to the
        // current distance from the goal.
        translation.reset(
            goal.getTranslation().getDistance(
                currentPose.getTranslation()));

        translation.setGoal(0);

        // Reset heading controller to the
        // current robot orientation.
        heading.reset(
            currentPose.getRotation().getRadians());

        heading.setGoal(
            goal.getRotation().getRadians());
    }

    // ==========================================
    // Execute
    // ==========================================

    @Override
    public void execute() {

        // Obtain position and velocity from
        // the same drivetrain state.
        var state = drivetrain.getState();
        var pose = state.Pose;

        // ======================================
        // Acquire target only once
        // ======================================

        if (goal == null) {

            acquireGoal(pose);

            // No valid target yet.
            if (goal == null) {
                settled.calculate(false);
                return;
            }
        }

        // ======================================
        // Calculate translation
        // ======================================

        // Vector from robot to goal.
        var error = goal.getTranslation()
            .minus(pose.getTranslation());

        // Remaining distance to goal.
        double distance = error.getNorm();

        // Decreasing distance means positive
        // speed toward the goal.
        double speed = MathUtil.clamp(
            -translation.calculate(distance),
            0,
            MAX_SPEED);

        // Normalize the error vector and
        // apply the commanded speed.
        //
        // Stop translation within tolerance
        // and prevent division by zero.
        double scale =
            distance >= DISTANCE_TOLERANCE
                ? speed / distance
                : 0;

        // ======================================
        // Calculate rotation
        // ======================================

        double omega = heading.calculate(
            pose.getRotation().getRadians());

        // ======================================
        // Convert field-relative velocities
        // to robot-relative velocities
        // ======================================

        var speeds =
            ChassisSpeeds.fromFieldRelativeSpeeds(
                error.getX() * scale,
                error.getY() * scale,
                MathUtil.clamp(
                    omega, -MAX_OMEGA, MAX_OMEGA),
                pose.getRotation());

        // ======================================
        // Send velocities to drivetrain
        // ======================================

        drivetrain.setControl(
            drive.withVelocityX(
                speeds.vxMetersPerSecond)
                .withVelocityY(
                    speeds.vyMetersPerSecond)
                .withRotationalRate(
                    speeds.omegaRadiansPerSecond));

        // ======================================
        // Check actual drivetrain velocity
        // ======================================

        var measured = state.Speeds;

        boolean slowEnough =
            Math.hypot(
                measured.vxMetersPerSecond,
                measured.vyMetersPerSecond)
                    < SETTLE_SPEED

            && Math.abs(
                measured.omegaRadiansPerSecond)
                    < SETTLE_OMEGA;

        // ======================================
        // Debounce command completion
        // ======================================

        // All three conditions must remain true
        // for the entire debounce period.
        finished = settled.calculate(
            translation.atGoal()
            && heading.atGoal()
            && slowEnough);
    }

    // ==========================================
    // Command completion
    // ==========================================

    @Override
    public boolean isFinished() {
        return finished;
    }

    // ==========================================
    // Command cleanup
    // ==========================================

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