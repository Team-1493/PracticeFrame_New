package frc.robot.commands;

import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Follow an optional approach path, then use the fused pose estimate to fine-tune position and heading. */
public class DriveToPose extends SequentialCommandGroup {
    // The tag path ends 0.50 m before the goal. Its last control point sits
    // another 0.25 m back to align the curve with the target heading.
    private static final double TAG_CONTROL_METERS = .25;
    private static final double PID_HANDOFF_METERS = 0.50;
    // Path exit speed and precision profile speed limit (m/s).
    private static final double PID_HANDOFF_SPEED = 1;
    // Below this speed (m/s), use the direction to the endpoint instead of measured motion.
    private static final double MIN_DIRECTION_SPEED_MPS = 0.10;
    // Linear limits in m/s and m/s². The motion profile plans gentler acceleration
    // than the final velocity command allows for feedback corrections.
    private static final double MAX_SPEED = 2.0;
    private static final double PROFILE_MAX_ACCEL = 2.0;
    private static final double MAX_ACCEL = 6.0;
    // Angular speed (rad/s) and acceleration (rad/s²) limits.
    private static final double MAX_OMEGA = 4.0;
    private static final double MAX_ALPHA = 3.0;
    // One inch, expressed in meters.
    private static final double DISTANCE_TOLERANCE = 0.0254;

    private final CommandSwerveDrivetrain drivetrain;
    private final Supplier<Optional<Pose2d>> goalSupplier;
    // Reuse one velocity request. Its X and Y axes move with the robot.
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric().
       withDriveRequestType(DriveRequestType.Velocity);

    // Each controller follows a motion profile. Translation controls remaining
    // distance in meters, while heading controls the robot angle in radians.
    private final ProfiledPIDController translation = new ProfiledPIDController(
        3, 0, 0, new TrapezoidProfile.Constraints(PID_HANDOFF_SPEED, PROFILE_MAX_ACCEL));
    // Each controller follows a motion profile. Translation controls remaining
    // distance in meters, while heading controls the robot angle in radians.
    private final ProfiledPIDController heading = new ProfiledPIDController(
        4, 0, 0.5, new TrapezoidProfile.Constraints(MAX_OMEGA, MAX_ALPHA));
    // Require 150 ms of continuous agreement before declaring the robot settled.
    private final Debouncer settled = new Debouncer(0.15);

    private final boolean tagApproach;
    private Pose2d goal;
    // Previous field-relative velocity and turn rate, used to limit changes each cycle.
    private Translation2d fieldVelocity;
    private double omega;
    private double lastTime;
    private boolean finished;

    // A fixed field goal uses the direct approach without tag-specific alignment.
    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
        this(drivetrain, () -> Optional.of(goal), false);
    }

    // Tag commands supply a goal that can depend on what is visible when scheduled.
    protected DriveToPose(CommandSwerveDrivetrain drivetrain,
                          Supplier<Optional<Pose2d>> goalSupplier, boolean tagApproach) {
        this.tagApproach = tagApproach;
        this.drivetrain = drivetrain;
        this.goalSupplier = goalSupplier;
        translation.setTolerance(DISTANCE_TOLERANCE);
        // Wrap angles so a turn from +179 to -179 degrees takes the short way around.
        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(Math.toRadians(1));
        // Reserve the drivetrain now and build a fresh approach each time this command runs.
        addCommands(Commands.defer(this::buildApproach, Set.of(drivetrain)));
    }


    // The approach path consists of:
    // follow -  a Pathplannr follow path command to get roughly lined up with the tag,
    // precision - a PID controlled approach to get to the final goal
    //
    // skip the path following if no pathplanner configured, already lined up, 
    // or handoff condition met  {abs(y_error) < 10cm AND x_error < handoff dist }
    // Note, a negaive x_error will satisfy the handoff condition so the robot doesn't double back!
    //
    private Command buildApproach() {
        // Select once per press. A missing target holds the drivetrain stopped.
        goal = goalSupplier.get().orElse(null);
        if (goal == null) {
            return Commands.run(this::stop, drivetrain).beforeStarting(this::stop);
        }

        // The scheduler initializes precision control once, updates it each cycle,
        // and calls stop on both normal completion and interruption.
        Command precision = new FunctionalCommand(
            this::startPrecision, this::executePrecision, interrupted -> stop(),
            () -> finished, drivetrain);
        var state = drivetrain.getStateCopy();
        // Skip path following if unavailable, close enough for precision control,
        // or already lined up on the final stretch of a tag approach.
        if (!AutoBuilder.isConfigured() || withinHandoff(state.Pose)
                || (tagApproach && alreadyOnFinalSegment(state.Pose, goal))) {
            return precision;
        }

        var path = approachPath(state.Pose, state.Speeds, goal, tagApproach);
        Command follow = AutoBuilder.followPath(path);
        // Tag paths already end at the handoff. Let the curve finish even if it
        // crosses the handoff region earlier during a sideways approach.
        if (!tagApproach) {
            // For a fixed goal, switch to precision control as soon as the handoff test passes.
            follow = follow.until(() -> withinHandoff(drivetrain.getState().Pose));
        }
        return follow.andThen(precision).handleInterrupt(this::stop);
    }

    // A fixed previous control point behind an already aligned robot can cause a reversal.
    static boolean alreadyOnFinalSegment(Pose2d start, Pose2d target) {
        // In target coordinates, negative X is behind the goal and Y is sideways.
        var local = start.relativeTo(target);
        return Math.abs(local.getY()) <= DISTANCE_TOLERANCE
            && local.getX() <= 0
            && local.getX() >= -(PID_HANDOFF_METERS + TAG_CONTROL_METERS);
    }

    private boolean withinHandoff(Pose2d pose) {
        // Check field Y within 10 cm and signed X error below 50 cm.
        // Any pose past the goal in positive X passes the X check.
        return Math.abs(pose.getY()-goal.getY())<.1 && (goal.getX()-pose.getX())<PID_HANDOFF_METERS; 
    }

    static PathPlannerPath approachPath(Pose2d start, ChassisSpeeds speeds, Pose2d target,
                                        boolean tagApproach) {
        // Convert measured motion to field axes so it can be compared with the path direction.
        var field = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, start.getRotation());
        var velocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        // The tag goal faces inward, so subtract along its heading to move away from the tag.
        var anchor = tagApproach
            ? target.getTranslation().minus(new Translation2d(PID_HANDOFF_METERS, target.getRotation()))
            : target.getTranslation();
        var direction = anchor.minus(start.getTranslation()).getAngle();
        // Start the curve along the current motion when the robot is already moving.
        var tangent = velocity.getNorm() >= MIN_DIRECTION_SPEED_MPS ? velocity.getAngle() : direction;

        // These angles describe the path tangents. GoalEndState sets the robot heading.
        var waypoints = PathPlannerPath.waypointsFromPoses(
            new Pose2d(start.getTranslation(), tangent),
            new Pose2d(anchor, direction));
        if (tagApproach) {
            // Place the incoming control point behind the endpoint to shape the final tangent.
            var previous = anchor.minus(new Translation2d(TAG_CONTROL_METERS, target.getRotation()));
            waypoints = List.of(waypoints.get(0), new Waypoint(previous, anchor, null));
        }

        // A null ideal state makes FollowPathCommand use measured chassis speeds and yaw.
        var path = new PathPlannerPath(waypoints,
            new PathConstraints(MAX_SPEED, PROFILE_MAX_ACCEL, MAX_OMEGA, MAX_ALPHA),
            null, new GoalEndState(PID_HANDOFF_SPEED, target.getRotation()));
        path.preventFlipping = true; // Both endpoints are already in field coordinates.
        return path;
    }

    private void startPrecision() {
        // Clear completion state from any previous run.
        finished = false;
        settled.calculate(false);
        var state = drivetrain.getState();
        var pose = state.Pose;
        var field = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, pose.getRotation());
        // Start the velocity limits from measured motion so the handoff is smooth.
        fieldVelocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        omega = field.omegaRadiansPerSecond;
        lastTime = Timer.getFPGATimestamp();

        // The distance decreases at the component of velocity along the approach.
        var error = goal.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();
        double closingSpeed = distance > 1e-6 ? error.dot(fieldVelocity) / distance : 0;
        // Moving toward the goal means remaining distance has a negative rate of change.
        translation.reset(distance, -MathUtil.clamp(closingSpeed, -MAX_SPEED, MAX_SPEED));
        translation.setGoal(0);
        heading.reset(pose.getRotation().getRadians(), omega);
        heading.setGoal(goal.getRotation().getRadians());
    }

    static Translation2d tagDirection(Translation2d error, Pose2d target) {
        // Correct cross-track error early, then travel along the tag normal.
        // Rotate into target coordinates so the sideways error is isolated on Y.
        var local = error.rotateBy(target.getRotation().unaryMinus());
        // Ignore tiny sideways offsets and give larger ones triple weight.
        // Normalize the result and rotate back to field axes to get direction only.
        double lateral = Math.abs(local.getY()) < DISTANCE_TOLERANCE / 2 ? 0 : local.getY();
        var correction = new Translation2d(local.getX(), 3 * lateral);
        return correction.div(correction.getNorm()).rotateBy(target.getRotation());
    }

    private void executePrecision() {
        var state = drivetrain.getState();
        var pose = state.Pose;
        var error = goal.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();

        // The profile and PID output describe changes in remaining distance.
        // Negate both to get a positive speed toward the goal.
        double feedback = translation.calculate(distance);
        double speed = MathUtil.clamp(
            -translation.getSetpoint().velocity - feedback, 0, MAX_SPEED);
        // Use v² = 2ad with 80% of the acceleration limit to leave braking margin.
        double brakingSpeed = Math.sqrt(2 * 0.8 * MAX_ACCEL * distance);
        // Inside position tolerance, request zero translation while heading can still adjust.
        var desired = new Translation2d();
        if (distance >= DISTANCE_TOLERANCE) {
            var direction = tagApproach ? tagDirection(error, goal) : error.div(distance);
            desired = direction.times(Math.min(speed, brakingSpeed));
        }
        double desiredOmega = MathUtil.clamp(
            heading.calculate(pose.getRotation().getRadians()), -MAX_OMEGA, MAX_OMEGA);

        // Cap elapsed time at 40 ms so a delayed cycle cannot cause a large velocity jump.
        double now = Timer.getFPGATimestamp();
        double dt = MathUtil.clamp(now - lastTime, 0, 0.04);
        lastTime = now;
        // Limit linear and angular velocity changes to what the acceleration limits allow.
        fieldVelocity = MathUtil.slewRateLimit(fieldVelocity, desired, dt, MAX_ACCEL);
        omega += MathUtil.clamp(desiredOmega - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);

        // Convert field velocities back to robot axes for the robot-centric request.
        var speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            fieldVelocity.getX(), fieldVelocity.getY(), omega, pose.getRotation());
        drivetrain.setControl(drive.withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));

        // Check actual motion as well as both controller goals. The robot must stay
        // below 0.10 m/s and 5 degrees/s for the settling interval.
        var measured = state.Speeds;
        boolean slowEnough =
            Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond) < 0.10
            && Math.abs(measured.omegaRadiansPerSecond) < Math.toRadians(5);
        finished = settled.calculate(translation.atGoal() && heading.atGoal() && slowEnough);
    }

    // Request zero motion on all three axes.
    private void stop() {
        drivetrain.setControl(drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }
}
