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

/** Drive to a fixed field pose using the drivetrain's fused pose estimate. */
public class DriveToPose extends SequentialCommandGroup {
    private static final double TAG_CONTROL_METERS = .25;
    private static final double PID_HANDOFF_METERS = 0.50;
    private static final double PID_HANDOFF_SPEED = 1;
    private static final double MIN_DIRECTION_SPEED_MPS = 0.10;
    private static final double MAX_SPEED = 2.0;
    private static final double PROFILE_MAX_ACCEL = 2.0;
    private static final double MAX_ACCEL = 6.0;
    private static final double MAX_OMEGA = 4.0;
    private static final double MAX_ALPHA = 3.0;
    private static final double DISTANCE_TOLERANCE = 0.0254;

    private final CommandSwerveDrivetrain drivetrain;
    private final Supplier<Optional<Pose2d>> goalSupplier;
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric().
       withDriveRequestType(DriveRequestType.Velocity);

    private final ProfiledPIDController translation = new ProfiledPIDController(
        3, 0, 0, new TrapezoidProfile.Constraints(PID_HANDOFF_SPEED, PROFILE_MAX_ACCEL));
    private final ProfiledPIDController heading = new ProfiledPIDController(
        4, 0, 0.5, new TrapezoidProfile.Constraints(MAX_OMEGA, MAX_ALPHA));
    private final Debouncer settled = new Debouncer(0.15);

    private final boolean tagApproach;
    private Pose2d goal;
    private Translation2d fieldVelocity;
    private double omega;
    private double lastTime;
    private boolean finished;

    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
        this(drivetrain, () -> Optional.of(goal), false);
    }

    protected DriveToPose(CommandSwerveDrivetrain drivetrain,
                          Supplier<Optional<Pose2d>> goalSupplier, boolean tagApproach) {
        this.tagApproach = tagApproach;
        this.drivetrain = drivetrain;
        this.goalSupplier = goalSupplier;
        translation.setTolerance(DISTANCE_TOLERANCE);
        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(Math.toRadians(1));
        addCommands(Commands.defer(this::buildApproach, Set.of(drivetrain)));
    }

    private Command buildApproach() {
        // Select once per press. A missing target holds the drivetrain stopped.
        goal = goalSupplier.get().orElse(null);
        if (goal == null) {
            return Commands.run(this::stop, drivetrain).beforeStarting(this::stop);
        }

        Command precision = new FunctionalCommand(
            this::startPrecision, this::executePrecision, interrupted -> stop(),
            () -> finished, drivetrain);
        var state = drivetrain.getStateCopy();
        if (!AutoBuilder.isConfigured() || withinHandoff(state.Pose)
                || (tagApproach && alreadyOnFinalSegment(state.Pose, goal))) {
            return precision;
        }

        var path = approachPath(state.Pose, state.Speeds, goal, tagApproach);
        Command follow = AutoBuilder.followPath(path);
        // Tag paths already end at the handoff. Let the curve finish even if it
        // crosses the handoff radius earlier during a sideways approach.
        if (!tagApproach) {
            follow = follow.until(() -> withinHandoff(drivetrain.getState().Pose));
        }
        return follow.andThen(precision).handleInterrupt(this::stop);
    }

    // A fixed previous control point behind an already aligned robot can cause a reversal.
    static boolean alreadyOnFinalSegment(Pose2d start, Pose2d target) {
        var local = start.relativeTo(target);
        return Math.abs(local.getY()) <= DISTANCE_TOLERANCE
            && local.getX() <= 0
            && local.getX() >= -(PID_HANDOFF_METERS + TAG_CONTROL_METERS);
    }

    private boolean withinHandoff(Pose2d pose) {
        //return pose.getTranslation().getDistance(goal.getTranslation()) <= PID_HANDOFF_METERS;
        return Math.abs(pose.getY()-goal.getY())<.1 && (goal.getX()-pose.getX())<PID_HANDOFF_METERS; 
    }

    static PathPlannerPath approachPath(Pose2d start, ChassisSpeeds speeds, Pose2d target,
                                        boolean tagApproach) {
        var field = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, start.getRotation());
        var velocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        // The tag goal faces inward, so subtract along its heading to move away from the tag.
        var anchor = tagApproach
            ? target.getTranslation().minus(new Translation2d(PID_HANDOFF_METERS, target.getRotation()))
            : target.getTranslation();
        var direction = anchor.minus(start.getTranslation()).getAngle();
        var tangent = velocity.getNorm() >= MIN_DIRECTION_SPEED_MPS ? velocity.getAngle() : direction;

        var waypoints = PathPlannerPath.waypointsFromPoses(
            new Pose2d(start.getTranslation(), tangent),
            new Pose2d(anchor, direction));
        if (tagApproach) {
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
        finished = false;
        settled.calculate(false);
        var state = drivetrain.getState();
        var pose = state.Pose;
        var field = ChassisSpeeds.fromRobotRelativeSpeeds(state.Speeds, pose.getRotation());
        fieldVelocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        omega = field.omegaRadiansPerSecond;
        lastTime = Timer.getFPGATimestamp();

        // The distance decreases at the component of velocity along the approach.
        var error = goal.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();
        double closingSpeed = distance > 1e-6 ? error.dot(fieldVelocity) / distance : 0;
        translation.reset(distance, -MathUtil.clamp(closingSpeed, -MAX_SPEED, MAX_SPEED));
        translation.setGoal(0);
        heading.reset(pose.getRotation().getRadians(), omega);
        heading.setGoal(goal.getRotation().getRadians());
    }

    static Translation2d tagDirection(Translation2d error, Pose2d target) {
        // Correct cross-track error early, then travel along the tag normal.
        var local = error.rotateBy(target.getRotation().unaryMinus());
        double lateral = Math.abs(local.getY()) < DISTANCE_TOLERANCE / 2 ? 0 : local.getY();
        var correction = new Translation2d(local.getX(), 3 * lateral);
        return correction.div(correction.getNorm()).rotateBy(target.getRotation());
    }

    private void executePrecision() {
        var state = drivetrain.getState();
        var pose = state.Pose;
        var error = goal.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();

        double feedback = translation.calculate(distance);
        double speed = MathUtil.clamp(
            -translation.getSetpoint().velocity - feedback, 0, MAX_SPEED);
        double brakingSpeed = Math.sqrt(2 * 0.8 * MAX_ACCEL * distance);
        var desired = new Translation2d();
        if (distance >= DISTANCE_TOLERANCE) {
            var direction = tagApproach ? tagDirection(error, goal) : error.div(distance);
            desired = direction.times(Math.min(speed, brakingSpeed));
        }
        double desiredOmega = MathUtil.clamp(
            heading.calculate(pose.getRotation().getRadians()), -MAX_OMEGA, MAX_OMEGA);

        double now = Timer.getFPGATimestamp();
        double dt = MathUtil.clamp(now - lastTime, 0, 0.04);
        lastTime = now;
        fieldVelocity = MathUtil.slewRateLimit(fieldVelocity, desired, dt, MAX_ACCEL);
        omega += MathUtil.clamp(desiredOmega - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);

        var speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
            fieldVelocity.getX(), fieldVelocity.getY(), omega, pose.getRotation());
        drivetrain.setControl(drive.withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));

        var measured = state.Speeds;
        boolean slowEnough =
            Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond) < 0.10
            && Math.abs(measured.omegaRadiansPerSecond) < Math.toRadians(5);
        finished = settled.calculate(translation.atGoal() && heading.atGoal() && slowEnough);
    }

    private void stop() {
        drivetrain.setControl(drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }
}
