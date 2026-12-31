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

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/**
 * Follow an optional path, then control position in the goal frame. With laser
 * alignment the goal faces the wall and only forward feedback changes at handoff.
 */
public class DriveToPose extends SequentialCommandGroup {
    protected enum Approach { DIRECT, ALIGNED, LASER_ONLY }

    private static final double CONTROL_METERS = 0.25;
    private static final double PID_HANDOFF_METERS = 0.50;
    private static final double MIN_DIRECTION_SPEED_MPS = 0.10;
    private static final double PATH_MAX_SPEED = 2.0;
    private static final double HANDOFF_LATERAL_METERS = 0.10;

    private final CommandSwerveDrivetrain drivetrain;
    private final Supplier<Optional<Pose2d>> goalSupplier;
    private final Approach approach;
    private final PosePrecisionController controller;
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric()
        .withDriveRequestType(DriveRequestType.Velocity);
    private boolean reachedGoal;

    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
        this(drivetrain, goal, null);
    }

    /** Goal is the nominal robot-center pose. Laser distance is measured from the sensor face. */
    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal, LaserAlignmentConfig laser) {
        this(drivetrain, () -> Optional.of(goal), laser == null ? Approach.DIRECT : Approach.ALIGNED, laser);
    }

    protected DriveToPose(CommandSwerveDrivetrain drivetrain, Supplier<Optional<Pose2d>> goalSupplier,
                          Approach approach, LaserAlignmentConfig laser) {
        this.drivetrain = drivetrain;
        this.goalSupplier = goalSupplier;
        this.approach = approach;
        controller = new PosePrecisionController(laser);
        addCommands(Commands.defer(this::buildApproach, Set.of(drivetrain)));
    }

    /** False on interruption or sensor failure, even when the command has finished. */
    public boolean reachedGoal() {
        return reachedGoal;
    }

    private Command buildApproach() {
        reachedGoal = false;
        var goal = goalSupplier.get().orElse(null);
        if (goal == null) return holdStopped();

        var precision = precisionCommand(goal);
        var state = drivetrain.getStateCopy();
        if (shouldSkipPath(state.Pose, goal)) return precision;
        return followApproach(state.Pose, state.Speeds, goal).andThen(precision).handleInterrupt(this::stop);
    }

    private Command holdStopped() {
        return Commands.run(this::stop, drivetrain).beforeStarting(this::stop);
    }

    private Command precisionCommand(Pose2d goal) {
        return new FunctionalCommand(
            () -> startPrecision(goal),
            this::executePrecision,
            interrupted -> {
                reachedGoal = !interrupted && controller.settled();
                stop();
            },
            () -> controller.settled() || controller.failed(),
            drivetrain);
    }

    private Command followApproach(Pose2d pose, ChassisSpeeds speeds, Pose2d goal) {
        boolean aligned = approach == Approach.ALIGNED;
        var follow = AutoBuilder.followPath(approachPath(pose, speeds, goal, aligned));
        // Aligned paths end at the handoff. Let them finish the approach curve.
        if (aligned) return follow;
        return follow.until(() -> withinHandoff(drivetrain.getState().Pose.relativeTo(goal)));
    }

    private boolean shouldSkipPath(Pose2d pose, Pose2d goal) {
        if (approach == Approach.LASER_ONLY || !AutoBuilder.isConfigured()) return true;
        return onFinalApproach(pose, goal, approach == Approach.ALIGNED);
    }

    static boolean onFinalApproach(Pose2d pose, Pose2d goal, boolean aligned) {
        var local = pose.relativeTo(goal);
        return withinHandoff(local) || (aligned && alreadyOnFinalSegment(local));
    }

    private static boolean alreadyOnFinalSegment(Pose2d local) {
        return Math.abs(local.getY()) <= PosePrecisionController.DISTANCE_TOLERANCE
            && local.getX() <= 0
            && local.getX() >= -(PID_HANDOFF_METERS + CONTROL_METERS);
    }

    private static boolean withinHandoff(Pose2d local) {
        // Signed distance lets an aligned robot correct overshoot without doubling back on a path.
        return Math.abs(local.getY()) <= HANDOFF_LATERAL_METERS && -local.getX() <= PID_HANDOFF_METERS;
    }

    static PathPlannerPath approachPath(Pose2d start, ChassisSpeeds speeds, Pose2d target,
                                        boolean aligned) {
        // Convert measured motion to field axes so it can be compared with the path direction.
        var field = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, start.getRotation());
        var velocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        // The aligned goal faces inward, so subtract along its heading to move away from the tag.
        var anchor = aligned
            ? target.getTranslation().minus(new Translation2d(PID_HANDOFF_METERS, target.getRotation()))
            : target.getTranslation();
        var direction = anchor.minus(start.getTranslation()).getAngle();
        // Start the curve along the current motion when the robot is already moving.
        var tangent = velocity.getNorm() >= MIN_DIRECTION_SPEED_MPS ? velocity.getAngle() : direction;

        // These angles describe the path tangents. GoalEndState sets the robot heading.
        var waypoints = PathPlannerPath.waypointsFromPoses(
            new Pose2d(start.getTranslation(), tangent),
            new Pose2d(anchor, direction));
        if (aligned) {
            // Place the incoming control point behind the endpoint to shape the final tangent.
            var previous = anchor.minus(new Translation2d(CONTROL_METERS, target.getRotation()));
            waypoints = List.of(waypoints.get(0), new Waypoint(previous, anchor, null));
        }

        // A null ideal state makes FollowPathCommand use measured chassis speeds and yaw.
        var path = new PathPlannerPath(waypoints,
            new PathConstraints(PATH_MAX_SPEED, PosePrecisionController.PROFILE_ACCEL,
                PosePrecisionController.MAX_OMEGA, PosePrecisionController.MAX_ALPHA),
            null, new GoalEndState(PosePrecisionController.MAX_SPEED, target.getRotation()));
        path.preventFlipping = true; // Both endpoints are already in field coordinates.
        return path;
    }

    private void startPrecision(Pose2d goal) {
        var state = drivetrain.getStateCopy();
        controller.reset(goal, state.Pose, state.Speeds, approach == Approach.LASER_ONLY,
            RobotController.getFPGATime());
    }

    private void executePrecision() {
        var state = drivetrain.getStateCopy();
        var speeds = controller.calculate(state.Pose, state.Speeds, RobotController.getFPGATime());
        drivetrain.setControl(drive.withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
    }

    private void stop() {
        drivetrain.setControl(drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }
}
