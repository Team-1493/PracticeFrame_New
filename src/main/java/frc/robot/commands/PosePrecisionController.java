package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

/** Shared precision control. X points along the goal heading, Y to its left. */
final class PosePrecisionController {
    static final double MAX_SPEED = 1.0; // m/s
    static final double PROFILE_ACCEL = 2.0; // m/s^2
    private static final double LATERAL_ACCEL = 4.0; // m/s^2
    static final double MAX_OMEGA = 4.0; // rad/s
    static final double MAX_ALPHA = 3.0; // rad/s^2
    static final double DISTANCE_TOLERANCE = 0.0254;
    private static final double MAX_ACCEL = 6.0; // m/s^2, including feedback
    private static final double HANDOFF_LATERAL = 0.03;
    private static final double FULL_SLOWDOWN_LATERAL = 0.10; // m
    private static final double MIN_FORWARD_FRACTION = 0.25;
    private static final double HANDOFF_ANGLE = Math.toRadians(3);
    private static final double MAX_RANGE_DISAGREEMENT = 0.15; // m
    private static final long INVALID_GRACE_US = 100_000;
    private static final long SETTLE_US = 150_000;

    private final LaserAlignmentConfig laser;
    private final ProfiledPIDController forward = new ProfiledPIDController(
        3, 0, 0, new Constraints(MAX_SPEED, PROFILE_ACCEL));
    private final ProfiledPIDController lateral = new ProfiledPIDController(
        5, 0, 0, new Constraints(MAX_SPEED, LATERAL_ACCEL));
    private final ProfiledPIDController heading = new ProfiledPIDController(
        4, 0, 0.5, new Constraints(MAX_OMEGA, MAX_ALPHA));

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
        heading.setTolerance(Math.toRadians(1));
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

    private void resetForward(double position, double speed) {
        double limit = usingLaser ? laser.maxSpeed() : MAX_SPEED;
        forward.setConstraints(new Constraints(limit, PROFILE_ACCEL));
        forward.setTolerance(usingLaser ? laser.tolerance() : DISTANCE_TOLERANCE);
        forward.reset(position, MathUtil.clamp(speed, -limit, limit));
    }

    ChassisSpeeds calculate(Pose2d pose, ChassisSpeeds speeds, long nowUs) {
        double dt = MathUtil.clamp((nowUs - lastUs) / 1e6, 0, 0.04);
        lastUs = nowUs;
        var local = pose.relativeTo(goal);
        var measured = ChassisSpeeds.fromRobotRelativeSpeeds(speeds, local.getRotation());
        double vx = forwardSpeed(local, measured.vxMetersPerSecond, nowUs);
        if (failed) return new ChassisSpeeds();

        double vy = linearSpeed(lateral, local.getY());
        double turn = heading.calculate(local.getRotation().getRadians(), 0);
        double desiredOmega = MathUtil.clamp(heading.getSetpoint().velocity + turn, -MAX_OMEGA, MAX_OMEGA);

        // During a dropout keep X exactly constant, even while correcting Y and yaw.
        double limit = usingLaser ? laser.maxSpeed() : MAX_SPEED;
        if (invalidSinceUs >= 0) {
            double lateralLimit = Math.sqrt(Math.max(0, limit * limit - vx * vx));
            vy = MathUtil.clamp(vy, -lateralLimit, lateralLimit);
        } else {
            // Leave room for lateral correction on approach without restricting reverse motion.
            double slowdown = MathUtil.clamp((Math.abs(local.getY()) - HANDOFF_LATERAL)
                / (FULL_SLOWDOWN_LATERAL - HANDOFF_LATERAL), 0, 1);
            vx = Math.min(vx, limit * MathUtil.interpolate(1.0, MIN_FORWARD_FRACTION, slowdown));
        }
        var desired = new Translation2d(vx, vy);
        if (invalidSinceUs < 0 && desired.getNorm() > limit) {
            desired = desired.times(limit / desired.getNorm());
        }
        velocity = MathUtil.slewRateLimit(velocity, desired, dt, MAX_ACCEL);
        omega += MathUtil.clamp(desiredOmega - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);

        // A configured laser must actually acquire and settle on the wall.
        boolean atGoal = (laser == null || usingLaser) && invalidSinceUs < 0
            && forward.atGoal() && lateral.atGoal() && heading.atGoal()
            && Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.05
            && Math.abs(omega) < Math.toRadians(5)
            && Math.abs(speeds.omegaRadiansPerSecond) < Math.toRadians(5);
        if (!atGoal) settledSinceUs = -1;
        else if (settledSinceUs < 0) settledSinceUs = nowUs;
        settled = atGoal && nowUs - settledSinceUs >= SETTLE_US;

        return ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), omega, local.getRotation());
    }

    private double forwardSpeed(Pose2d local, double measuredVx, long nowUs) {
        if (laser == null) return linearSpeed(forward, local.getX());

        // A positive remaining distance means the robot is behind the goal.
        double remaining = -local.getX();
        if (!usingLaser) {
            boolean aligned = Math.abs(local.getY()) <= HANDOFF_LATERAL
                && Math.abs(local.getRotation().getRadians()) <= HANDOFF_ANGLE;
            double beforeHandoff = remaining - laser.handoffDistance();
            if (beforeHandoff > 0) {
                // Leave room to decelerate to the laser speed, or stop to finish aligning.
                double exitSpeed = aligned ? 0.9 * laser.maxSpeed() : 0;
                double cap = Math.sqrt(exitSpeed * exitSpeed + 2 * PROFILE_ACCEL * beforeHandoff);
                return Math.min(linearSpeed(forward, local.getX()), cap);
            }
            if (!aligned || Math.abs(measuredVx) > laser.maxSpeed()) return 0;
        }

        double gap = laser.sensor().getFreshDistanceMeters();
        if (!Double.isFinite(gap)) {
            checkDropout(nowUs);
            return usingLaser ? velocity.getX() : 0;
        }

        // The laser measures remaining gap in the opposite direction to goal-frame X.
        double x = laser.targetDistance() - gap;
        if (!usingLaser && Math.abs(x - local.getX()) > MAX_RANGE_DISAGREEMENT) {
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
        double brakingSpeed = Math.sqrt(2 * 0.8 * MAX_ACCEL * Math.abs(position));
        return MathUtil.clamp(speed, -brakingSpeed, brakingSpeed);
    }

    boolean usingLaser() { return usingLaser; }
    boolean failed() { return failed; }
    boolean settled() { return settled; }
}
