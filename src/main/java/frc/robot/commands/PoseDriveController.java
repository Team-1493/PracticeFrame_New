package frc.robot.commands;

import java.util.Optional;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.robot.commands.DriveToPose.DrivePhase;
import frc.robot.commands.DriveToPose.DriveResult;

/** One controller owns both axes and heading through the handoff. All time inputs are seconds. */
final class PoseDriveController {
    private static final double MAX_SPEED = 2.0;
    private static final double PROFILE_MAX_ACCEL = 2.0;
    private static final double MAX_ACCEL = 6.0;
    private static final double MAX_OMEGA = 4.0;
    private static final double MAX_ALPHA = 3.0;
    private static final double DISTANCE_TOLERANCE = 0.0254;
    private static final double LATERAL_TOLERANCE = 0.015;
    private static final double MAX_GAP_DISAGREEMENT = 0.10;
    private static final double MAX_LATERAL_ERROR = 0.10;
    private static final double MAX_HANDOFF_ANGLE = Math.toRadians(5);
    private static final double MAX_HANDOFF_SPEED = 0.5;
    private static final double SPEED_MATCH_TIME = 0.20;

    private static final double OVERALL_TIMEOUT = 5.0;
    private static final double ACQUIRE_TIMEOUT = 1.0;
    private static final double HANDOFF_DEBOUNCE = 0.10;
    private static final double SETTLE_TIMEOUT = 1.0;
    private static final double SETTLE_DEBOUNCE = 0.15;

    private final ProfiledPIDController translation = new ProfiledPIDController(
        3, 0, 0, new TrapezoidProfile.Constraints(MAX_SPEED, PROFILE_MAX_ACCEL));
    private final ProfiledPIDController heading = new ProfiledPIDController(
        4, 0, 0.5, new TrapezoidProfile.Constraints(MAX_OMEGA, MAX_ALPHA));
    private final PIDController forward = new PIDController(3, 0, 0);
    private final PIDController lateral = new PIDController(3, 0, 0);
    private final LaserAlignmentConfig laser;

    private Pose2d goal;
    private Pose2d approach;
    private Translation2d fieldVelocity;
    private double omega;
    private double startTime, lastTime;
    // NaN means this window has not started. Only the debounce windows can restart.
    private double acquisitionStart, plausibleSince, settlingStart, alignedSince;
    private DrivePhase phase = DrivePhase.APPROACH;
    private DriveResult result = DriveResult.RUNNING;

    PoseDriveController(Optional<LaserAlignmentConfig> laser) {
        this.laser = laser.orElse(null);
        translation.setTolerance(DISTANCE_TOLERANCE);
        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(Math.toRadians(1));
    }

    DrivePhase getPhase() { return phase; }
    DriveResult getResult() { return result; }

    void interrupt() {
        if (result == DriveResult.RUNNING) result = DriveResult.INTERRUPTED;
    }

    void reset(Optional<Pose2d> target, Pose2d pose, ChassisSpeeds measured, double now) {
        result = DriveResult.RUNNING;
        phase = DrivePhase.APPROACH;
        startTime = lastTime = now;
        acquisitionStart = plausibleSince = settlingStart = alignedSince = Double.NaN;
        if (target.isEmpty()) {
            result = DriveResult.NO_TARGET;
            return;
        }
        goal = target.get();
        approach = goal;
        if (laser != null) {
            // Stop short if the sensor never acquires. Starting closer needs no backtracking.
            double x = Math.max(-laser.handoffDistance(), pose.relativeTo(goal).getX());
            approach = goal.transformBy(new Transform2d(x, 0, Rotation2d.kZero));
        }

        var field = ChassisSpeeds.fromRobotRelativeSpeeds(measured, pose.getRotation());
        fieldVelocity = new Translation2d(field.vxMetersPerSecond, field.vyMetersPerSecond);
        omega = field.omegaRadiansPerSecond;
        var error = approach.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();
        double closing = distance > 1e-6 ? error.dot(fieldVelocity) / distance : 0;
        translation.reset(distance, -MathUtil.clamp(closing, -MAX_SPEED, MAX_SPEED));
        translation.setGoal(0);
        heading.reset(pose.getRotation().getRadians());
        heading.setGoal(goal.getRotation().getRadians());
    }

    ChassisSpeeds calculate(Pose2d pose, ChassisSpeeds measured, double now) {
        if (result != DriveResult.RUNNING) return new ChassisSpeeds();
        if (now - startTime >= OVERALL_TIMEOUT) return finish(DriveResult.TIMEOUT);
        if (now - settlingStart >= SETTLE_TIMEOUT) return finish(DriveResult.SETTLE_TIMEOUT);

        var offset = pose.relativeTo(goal);
        double speed = Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
        double gap = laser == null ? Double.NaN : laser.sensor().getFreshDistanceMeters();
        if (laser != null && phase == DrivePhase.APPROACH) {
            checkHandoff(offset, speed, gap, now);
            if (result != DriveResult.RUNNING) return new ChassisSpeeds();
        }

        Translation2d desired;
        boolean positionGood;
        boolean near;
        if (laser != null && phase != DrivePhase.APPROACH) {
            if (!plausibleGap(offset, gap)) return finish(DriveResult.LASER_LOST);
            desired = precisionVelocity(offset, gap);
            positionGood = Math.abs(gap - laser.targetDistance()) <= laser.tolerance()
                && Math.abs(offset.getY()) <= LATERAL_TOLERANCE;
            // Enter settling within a few tolerances. At kP=3, going from 10 cm to
            // 5 mm alone takes about one second, before the completion debounce.
            near = Math.abs(gap - laser.targetDistance()) <= 5 * laser.tolerance()
                && Math.abs(offset.getY()) <= 5 * LATERAL_TOLERANCE;
        } else {
            var error = approach.getTranslation().minus(pose.getTranslation());
            desired = approachVelocity(error, now);
            // Arriving at the handoff point is never success in laser mode.
            positionGood = laser == null && translation.atGoal();
            near = laser == null && error.getNorm() <= 0.10;
        }

        double desiredOmega = MathUtil.clamp(
            heading.calculate(pose.getRotation().getRadians()), -MAX_OMEGA, MAX_OMEGA);
        if (near && Math.abs(offset.getRotation().getRadians()) <= MAX_HANDOFF_ANGLE
                && phase != DrivePhase.SETTLING) {
            phase = DrivePhase.SETTLING;
            settlingStart = now;
        }

        boolean slow = speed < 0.10 && Math.abs(measured.omegaRadiansPerSecond) < Math.toRadians(5);
        if (positionGood && heading.atGoal() && slow) {
            if (Double.isNaN(alignedSince)) alignedSince = now;
            if (now - alignedSince >= SETTLE_DEBOUNCE) return finish(DriveResult.SUCCESS);
        } else {
            alignedSince = Double.NaN;
        }

        double dt = MathUtil.clamp(now - lastTime, 0, 0.04);
        lastTime = now;
        fieldVelocity = MathUtil.slewRateLimit(fieldVelocity, desired, dt, MAX_ACCEL);
        omega += MathUtil.clamp(desiredOmega - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);
        return ChassisSpeeds.fromFieldRelativeSpeeds(
            fieldVelocity.getX(), fieldVelocity.getY(), omega, pose.getRotation());
    }

    private double handoffSpeed() {
        return Math.min(MAX_HANDOFF_SPEED, laser.maxSpeed());
    }

    private boolean laserReady(double now) {
        return now - plausibleSince >= HANDOFF_DEBOUNCE;
    }

    private void checkHandoff(Pose2d offset, double speed, double gap, double now) {
        // Validate the sensor during braking. Range and speed still gate the transfer.
        if (!plausibleGap(offset, gap)) {
            plausibleSince = Double.NaN;
        } else if (Double.isNaN(plausibleSince)) {
            plausibleSince = now;
        }

        boolean inRange = Math.abs(offset.getX()) <= laser.handoffDistance() + DISTANCE_TOLERANCE
            && facingSurface(offset)
            && speed <= handoffSpeed();
        if (inRange && Double.isNaN(acquisitionStart)) acquisitionStart = now;
        if (now - acquisitionStart >= ACQUIRE_TIMEOUT) {
            result = DriveResult.LASER_UNAVAILABLE;
            return;
        }
        if (inRange && laserReady(now)) {
            forward.reset();
            lateral.reset();
            phase = DrivePhase.PRECISION;
        }
    }

    private boolean plausibleGap(Pose2d offset, double gap) {
        // A forward move along goal X should reduce the measured gap by the same amount.
        double expected = laser.targetDistance() - offset.getX();
        return Double.isFinite(gap) && gap > 0
            && Math.abs(gap - expected) <= MAX_GAP_DISAGREEMENT && facingSurface(offset);
    }

    private boolean facingSurface(Pose2d offset) {
        return Math.abs(offset.getY()) <= MAX_LATERAL_ERROR
            && Math.abs(offset.getRotation().getRadians()) <= MAX_HANDOFF_ANGLE;
    }

    private Translation2d precisionVelocity(Pose2d offset, double gap) {
        // Positive goal X closes the gap. Goal Y and yaw remain pose-controlled.
        double vx = -forward.calculate(gap, laser.targetDistance());
        double vy = lateral.calculate(offset.getY(), 0);
        var velocity = new Translation2d(vx, vy);
        double limit = Math.min(laser.maxSpeed(), MAX_SPEED);
        if (velocity.getNorm() > limit) velocity = velocity.times(limit / velocity.getNorm());
        return velocity.rotateBy(goal.getRotation());
    }

    private Translation2d approachVelocity(Translation2d error, double now) {
        double distance = error.getNorm();
        double feedback = translation.calculate(distance);
        double speed = MathUtil.clamp(-translation.getSetpoint().velocity - feedback, 0, MAX_SPEED);
        double brakingSpeed = Math.sqrt(2 * 0.8 * MAX_ACCEL * distance);
        if (laser != null) {
            // Reach the transfer speed just before the staging tolerance, giving the
            // measured velocity time to follow the command. Leave 5% tracking margin.
            double entrySpeed = 0.95 * handoffSpeed();
            double matchDistance = DISTANCE_TOLERANCE + entrySpeed * SPEED_MATCH_TIME;
            if (distance <= matchDistance && laserReady(now)
                    && error.dot(fieldVelocity) > 0) {
                // Keep rolling toward the staging point while measured speed catches up.
                // Still brake to a stop there if the transfer never becomes possible.
                return error.times(Math.min(entrySpeed, brakingSpeed) / distance);
            }
            double brakingDistance = Math.max(0, distance - matchDistance);
            speed = Math.min(speed, Math.sqrt(entrySpeed * entrySpeed
                + 2 * PROFILE_MAX_ACCEL * brakingDistance));
        }
        return distance >= DISTANCE_TOLERANCE
            ? error.times(Math.min(speed, brakingSpeed) / distance)
            : new Translation2d();
    }

    private ChassisSpeeds finish(DriveResult outcome) {
        result = outcome;
        return new ChassisSpeeds();
    }
}
