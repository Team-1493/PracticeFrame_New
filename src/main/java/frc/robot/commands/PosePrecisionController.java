package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

/** Shared precision control. X points along the goal heading, Y to its left. */
final class PosePrecisionController {
    // Profile limits are also used for the PathPlanner handoff.
    static final double MAX_SPEED = 1.0; // m/s
    static final double PROFILE_ACCEL = 2.0; // m/s^2
    static final double MAX_OMEGA = 4.0; // rad/s
    static final double MAX_ALPHA = 3.0; // rad/s^2
    private static final double LATERAL_ACCEL = 4.0; // m/s^2
    private static final double MAX_ACCEL = 6.0; // m/s^2, including feedback
    private static final double BRAKING_MARGIN = 0.8;
    private static final double MAX_DT = 0.04; // seconds

    private static final double FORWARD_KP = 3.0;
    private static final double LATERAL_KP = 5.0;
    private static final double HEADING_KP = 4.0;
    private static final double HEADING_KD = 0.5;

    // Lateral priority and LaserCAN acquisition.
    private static final double HANDOFF_LATERAL = 0.03; // m
    private static final double FULL_SLOWDOWN_LATERAL = 0.10; // m
    private static final double MIN_FORWARD_FRACTION = 0.25;
    private static final double HANDOFF_ANGLE = Math.toRadians(3);
    private static final double HANDOFF_SPEED_FACTOR = 0.9;
    private static final double MAX_RANGE_DISAGREEMENT = 0.15; // m
    private static final long INVALID_GRACE_US = 100_000;

    // Completion criteria.
    static final double DISTANCE_TOLERANCE = 0.0254; // m
    private static final double HEADING_TOLERANCE = Math.toRadians(1);
    private static final double STOP_SPEED = 0.05; // m/s
    private static final double STOP_OMEGA = Math.toRadians(5);
    private static final long SETTLE_US = 150_000;

    private final LaserAlignmentConfig laser;
    private final ProfiledPIDController forward = new ProfiledPIDController(
        FORWARD_KP, 0, 0, new Constraints(MAX_SPEED, PROFILE_ACCEL));
    private final ProfiledPIDController lateral = new ProfiledPIDController(
        LATERAL_KP, 0, 0, new Constraints(MAX_SPEED, LATERAL_ACCEL));
    private final ProfiledPIDController heading = new ProfiledPIDController(
        HEADING_KP, 0, HEADING_KD, new Constraints(MAX_OMEGA, MAX_ALPHA));

    private Pose2d goal;
    private Translation2d velocity;
    private double omega;
    private long lastUs;
    private long invalidSinceUs;
    private long settledSinceUs;
    private boolean usingLaser;
    private boolean failed;
    private boolean settled;

    PosePrecisionController(LaserAlignmentConfig laser) {
        this.laser = laser;
        lateral.setTolerance(DISTANCE_TOLERANCE);
        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(HEADING_TOLERANCE);
    }

    void reset(Pose2d goal, Pose2d pose, ChassisSpeeds speeds, boolean laserOnly, long nowUs) {
        this.goal = goal;
        usingLaser = laserOnly;
        failed = false;
        settled = false;
        lastUs = nowUs;
        invalidSinceUs = -1;
        settledSinceUs = -1;

        var local = pose.relativeTo(goal);
        var measured = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, local.getRotation());
        velocity = new Translation2d(measured.vxMetersPerSecond, measured.vyMetersPerSecond);
        omega = measured.omegaRadiansPerSecond;
        lateral.reset(local.getY(), measured.vyMetersPerSecond);
        heading.reset(local.getRotation().getRadians(), omega);
        double x = local.getX();
        if (laserOnly) {
            double gap = laser.sensor().getFreshDistanceMeters();
            if (Double.isFinite(gap)) x = laser.targetDistance() - gap;
            else checkDropout(nowUs);
        }
        resetForward(x, measured.vxMetersPerSecond);
    }

    private double speedLimit() {
        return usingLaser ? laser.maxSpeed() : MAX_SPEED;
    }

    private void resetForward(double position, double speed) {
        double limit = speedLimit();
        forward.setConstraints(new Constraints(limit, PROFILE_ACCEL));
        forward.setTolerance(usingLaser ? laser.tolerance() : DISTANCE_TOLERANCE);
        forward.reset(position, MathUtil.clamp(speed, -limit, limit));
    }

    ChassisSpeeds calculate(Pose2d pose, ChassisSpeeds speeds, long nowUs) {
        double dt = elapsedTime(nowUs);
        var local = pose.relativeTo(goal);
        var measured = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, local.getRotation());
        double vx = forwardSpeed(local, measured.vxMetersPerSecond, nowUs);
        if (failed) return new ChassisSpeeds();

        double vy = linearSpeed(lateral, local.getY());
        double turn = headingSpeed(local);
        var desired = limitTranslation(vx, vy, local.getY());
        applyAccelerationLimits(desired, turn, dt);
        updateSettled(speeds, nowUs);

        return ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), omega, local.getRotation());
    }

    private double elapsedTime(long nowUs) {
        double dt = MathUtil.clamp((nowUs - lastUs) / 1e6, 0, MAX_DT);
        lastUs = nowUs;
        return dt;
    }

    private double headingSpeed(Pose2d local) {
        double feedback = heading.calculate(local.getRotation().getRadians(), 0);
        return MathUtil.clamp(heading.getSetpoint().velocity + feedback, -MAX_OMEGA, MAX_OMEGA);
    }

    private Translation2d limitTranslation(double vx, double vy, double lateralError) {
        double limit = speedLimit();
        if (invalidSinceUs >= 0) {
            // Keep X constant during a dropout. Only Y can use the remaining speed.
            double lateralLimit = Math.sqrt(Math.max(0, limit * limit - vx * vx));
            return new Translation2d(vx, MathUtil.clamp(vy, -lateralLimit, lateralLimit));
        }

        // Leave room for lateral correction without restricting reverse motion.
        double slowdown = MathUtil.clamp((Math.abs(lateralError) - HANDOFF_LATERAL)
            / (FULL_SLOWDOWN_LATERAL - HANDOFF_LATERAL), 0, 1);
        double forwardLimit = limit * MathUtil.interpolate(1.0, MIN_FORWARD_FRACTION, slowdown);
        var desired = new Translation2d(Math.min(vx, forwardLimit), vy);
        double speed = desired.getNorm();
        return speed > limit ? desired.times(limit / speed) : desired;
    }

    private void applyAccelerationLimits(Translation2d desired, double desiredOmega, double dt) {
        velocity = MathUtil.slewRateLimit(velocity, desired, dt, MAX_ACCEL);
        omega += MathUtil.clamp(desiredOmega - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);
    }

    private void updateSettled(ChassisSpeeds speeds, long nowUs) {
        // A configured laser must actually acquire and settle on the wall.
        boolean atGoal = (laser == null || usingLaser) && invalidSinceUs < 0
            && forward.atGoal() && lateral.atGoal() && heading.atGoal()
            && Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < STOP_SPEED
            && Math.abs(omega) < STOP_OMEGA
            && Math.abs(speeds.omegaRadiansPerSecond) < STOP_OMEGA;
        if (!atGoal) settledSinceUs = -1;
        else if (settledSinceUs < 0) settledSinceUs = nowUs;
        settled = atGoal && nowUs - settledSinceUs >= SETTLE_US;
    }

    private double forwardSpeed(Pose2d local, double measuredVx, long nowUs) {
        if (laser == null) return linearSpeed(forward, local.getX());
        if (usingLaser) return laserSpeed(local.getX(), measuredVx, nowUs);

        boolean aligned = Math.abs(local.getY()) <= HANDOFF_LATERAL
            && Math.abs(local.getRotation().getRadians()) <= HANDOFF_ANGLE;
        double beforeHandoff = -local.getX() - laser.handoffDistance();
        if (beforeHandoff > 0) {
            // Leave room to decelerate to the laser speed, or stop to finish aligning.
            double exitSpeed = aligned ? HANDOFF_SPEED_FACTOR * laser.maxSpeed() : 0;
            double cap = Math.sqrt(exitSpeed * exitSpeed + 2 * PROFILE_ACCEL * beforeHandoff);
            return Math.min(linearSpeed(forward, local.getX()), cap);
        }
        if (!aligned || Math.abs(measuredVx) > laser.maxSpeed()) return 0;
        return laserSpeed(local.getX(), measuredVx, nowUs);
    }

    private double laserSpeed(double poseX, double measuredVx, long nowUs) {
        double gap = laser.sensor().getFreshDistanceMeters();
        if (!Double.isFinite(gap)) {
            checkDropout(nowUs);
            return usingLaser ? velocity.getX() : 0;
        }

        // The laser measures remaining gap in the opposite direction to goal-frame X.
        double x = laser.targetDistance() - gap;
        if (!usingLaser && Math.abs(x - poseX) > MAX_RANGE_DISAGREEMENT) {
            failed = true;
            return 0;
        }
        if (!usingLaser || invalidSinceUs >= 0) {
            // Re-seed only X on acquisition or recovery. Y and yaw continue uninterrupted.
            usingLaser = true;
            resetForward(x, measuredVx);
        }
        invalidSinceUs = -1;
        return linearSpeed(forward, x);
    }

    private void checkDropout(long nowUs) {
        if (invalidSinceUs < 0) invalidSinceUs = nowUs;
        // The sensor already applies its 100 ms frame-age limit. Never stack the timers.
        if (!laser.sensor().hasFreshFrame() || nowUs - invalidSinceUs > INVALID_GRACE_US) failed = true;
    }

    private static double linearSpeed(ProfiledPIDController controller, double position) {
        double feedback = controller.calculate(position, 0);
        double speed = controller.getSetpoint().velocity + feedback;
        double brakingSpeed = Math.sqrt(2 * BRAKING_MARGIN * MAX_ACCEL * Math.abs(position));
        return MathUtil.clamp(speed, -brakingSpeed, brakingSpeed);
    }

    boolean usingLaser() { return usingLaser; }
    boolean failed() { return failed; }
    boolean settled() { return settled; }
}
