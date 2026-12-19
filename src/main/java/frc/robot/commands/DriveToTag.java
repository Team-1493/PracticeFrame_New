package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

public class DriveToTag extends Command {

    // ==========================================
    // Motion constraints
    // ==========================================

    private static final double MAX_SPEED = 2.0;
    

    // Acceleration for planned motion, used in the ProfiledPIDController
    private static final double PROFILE_MAX_ACCEL = 2.0;

    // Maximum acceleration for velocity corrections
    // This is used to limit velocity changes called for by the ProfiledPIDController
    // when the robot starts at a non-zero velocity
    // ex)  robot has initial vx = -2, but the required velocity calculated by the profiller is vx = +2
    private static final double MAX_ACCEL = 6.0;    
    
    private static final double MAX_OMEGA = 4.0;
    private static final double MAX_ALPHA = 3.0;

    private static final double DISTANCE_TOLERANCE =
        0.0254;

    // ==========================================
    // Goal transformation
    // ==========================================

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
    // Translation controller
    // ==========================================

    private final ProfiledPIDController translation =
        new ProfiledPIDController(
            3, 0, 0,
            new TrapezoidProfile.Constraints(
                MAX_SPEED, PROFILE_MAX_ACCEL));

    // ==========================================
    // Heading controller
    // ==========================================

    private final ProfiledPIDController heading =
        new ProfiledPIDController(
            4, 0, 0.5,
            new TrapezoidProfile.Constraints(
                MAX_OMEGA, MAX_ALPHA));

    // ==========================================
    // Completion debouncer
    // ==========================================

    private final Debouncer settled =
        new Debouncer(0.15);

    // ==========================================
    // Command state
    // ==========================================

    private Pose2d goal;
    private boolean finished;

    // Previous commanded field-relative velocity
    private Translation2d fieldVelocity;

    // Previous commanded rotational velocity
    private double omega;

    private double lastTime;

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
        heading.setTolerance(Math.toRadians(1));

        addRequirements(drivetrain, vision);
    }

    // ==========================================
    // Initialize
    // ==========================================

    @Override
    public void initialize() {

        goal = null;
        finished = false;

        settled.calculate(false);

        // Get the actual robot velocity.
        var state = drivetrain.getState();

        // Convert robot-relative velocity
        // to field-relative velocity.
        var field =
            ChassisSpeeds.fromRobotRelativeSpeeds(
                state.Speeds,
                state.Pose.getRotation());

        // Initialize the acceleration limiter
        // with the current robot velocity.
        fieldVelocity = new Translation2d(
            field.vxMetersPerSecond,
            field.vyMetersPerSecond);

        omega = field.omegaRadiansPerSecond;

        lastTime = Timer.getFPGATimestamp();

        // Do not stop the drivetrain here.
    }

    // ==========================================
    // Acquire target
    // ==========================================

    private void acquireGoal(
            Pose2d pose,
            ChassisSpeeds measured) {

        int tagId = vision.getFrontAprilTagID();

        var tag =
            PhotonVisionSubsystem.kTagLayout
                .getTagPose(tagId);

        if (tag.isEmpty()) {
            return;
        }

        // Calculate goal from field layout.
        goal = tag.get()
            .transformBy(TAG_TO_GOAL)
            .toPose2d();

        // Calculate vector to goal.
        var error = goal.getTranslation()
            .minus(pose.getTranslation());

        double distance = error.getNorm();

        // Convert measured velocity to
        // field-relative coordinates.
        var field =
            ChassisSpeeds.fromRobotRelativeSpeeds(
                measured,
                pose.getRotation());

        // Project the robot velocity onto
        // the direction toward the goal.
        double closingSpeed = distance > 1e-6
            ? (error.getX() * field.vxMetersPerSecond
                + error.getY() * field.vyMetersPerSecond)
                / distance
            : 0;

        // Initialize translation profile using
        // both current distance and velocity.
        translation.reset(
            distance,
            -MathUtil.clamp(
                closingSpeed,
                -MAX_SPEED,
                MAX_SPEED));

        translation.setGoal(0);

        // Initialize heading controller.
        heading.reset(
            pose.getRotation().getRadians());

        heading.setGoal(
            goal.getRotation().getRadians());
    }

    // ==========================================
    // Execute
    // ==========================================

    @Override
    public void execute() {

        var state = drivetrain.getState();
        var pose = state.Pose;

        // Acquire target once.
        if (goal == null) {
            acquireGoal(pose, state.Speeds);
        }

        // If no tag is available, smoothly
        // decelerate toward zero velocity.
        Translation2d desired = new Translation2d();

        double desiredOmega = 0;

        if (goal != null) {

            // ==================================
            // Calculate translation
            // ==================================

            var error = goal.getTranslation()
                .minus(pose.getTranslation());

            double distance = error.getNorm();

            // PID feedback
            double feedback =
                translation.calculate(distance);

            // Profile velocity feedforward
            double speed = MathUtil.clamp(
                -translation.getSetpoint().velocity
                    - feedback,
                0,
                MAX_SPEED);

            if (distance >= DISTANCE_TOLERANCE) {

                // Limit approach speed using the
                // remaining stopping distance.
                // Use 80% of nominal acceleration
                // for the braking calculation.
                double brakingSpeed =
                    Math.sqrt(
                        2 * 0.8 * MAX_ACCEL * distance);

                speed = Math.min(
                    speed,
                    brakingSpeed);

                // Calculate desired field-relative
                // velocity vector.
                desired = error.times(
                    speed / distance);
            }

            // ==================================
            // Calculate rotation
            // ==================================

            desiredOmega = MathUtil.clamp(
                heading.calculate(
                    pose.getRotation().getRadians()),
                -MAX_OMEGA,
                MAX_OMEGA);
        }

        // ======================================
        // Calculate actual elapsed time
        // ======================================

        double now = Timer.getFPGATimestamp();

        double dt = MathUtil.clamp(
            now - lastTime,
            0,
            0.04);

        lastTime = now;

        // ======================================
        // Limit translational acceleration
        // ======================================

        fieldVelocity = MathUtil.slewRateLimit(
            fieldVelocity,
            desired,
            dt,
            MAX_ACCEL);

        // ======================================
        // Limit rotational acceleration
        // ======================================

        omega += MathUtil.clamp(
            desiredOmega - omega,
            -MAX_ALPHA * dt,
            MAX_ALPHA * dt);

        // ======================================
        // Convert to robot-relative velocities
        // ======================================

        var speeds =
            ChassisSpeeds.fromFieldRelativeSpeeds(
                fieldVelocity.getX(),
                fieldVelocity.getY(),
                omega,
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
                    < 0.10

            && Math.abs(
                measured.omegaRadiansPerSecond)
                    < Math.toRadians(5);

        // ======================================
        // Debounce completion
        // ======================================

        finished = settled.calculate(
            goal != null
            && translation.atGoal()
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

        drivetrain.setControl(
            drive.withVelocityX(0)
                .withVelocityY(0)
                .withRotationalRate(0));
    }
}