package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;

/**
 * Approach a wall using the forward LaserCAN, holding the starting line
 * while turning to the requested absolute field heading.
 * Target is the sensor-face gap in meters. Can back up to correct an overshoot.
 * Hold forward speed through up to 100 ms of invalid returns. A stale CAN
 * stream ends the command without adding another grace period.
 */
public class DriveToWall extends Command {
    private final CommandSwerveDrivetrain drivetrain;
    private final LaserCanSubsystem laser;
    private final SwerveRequest.RobotCentric request = new SwerveRequest.RobotCentric()
        .withDriveRequestType(DriveRequestType.Velocity);
    private final Controller controller;
    private final Debouncer settled = new Debouncer(0.15);
    private long lastTimeUs;
    private boolean finished;

    public DriveToWall(CommandSwerveDrivetrain drivetrain, LaserCanSubsystem laser,
                       double targetMeters, Rotation2d targetHeading) {
        this.drivetrain = drivetrain;
        this.laser = laser;
        controller = new Controller(targetMeters, targetHeading);
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        var state = drivetrain.getStateCopy();
        controller.reset(state.Pose, state.Speeds);
        settled.calculate(false);
        lastTimeUs = RobotController.getFPGATime();
        finished = controller.shouldStop(laser.hasFreshFrame(), laser.getFreshDistanceMeters(), lastTimeUs);
        if (finished) stop();
    }

    @Override
    public void execute() {
        long nowUs = RobotController.getFPGATime();
        double gap = laser.getFreshDistanceMeters();
        if (finished || controller.shouldStop(laser.hasFreshFrame(), gap, nowUs)) {
            finished = true;
            stop();
            return;
        }
        var state = drivetrain.getStateCopy();
        var speeds = controller.calculate(state.Pose, gap, (nowUs - lastTimeUs) / 1e6);
        lastTimeUs = nowUs;
        drivetrain.setControl(request.withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
        finished = settled.calculate(Double.isFinite(gap) && controller.atTarget(state.Speeds));
    }

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        stop();
    }

    private void stop() {
        drivetrain.setControl(request.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }

    static final class Controller {
        private static final long INVALID_GRACE_US = 100_000;
        private long invalidSinceUs;
        private static final double MAX_ACCEL = 4.0; // m/s^2
        private static final double MAX_ALPHA = 6.0; // rad/s^2
        private final PIDController range = new PIDController(3, 0, 0);
        private final PIDController lateral = new PIDController(3, 0, 0);
        private final PIDController heading = new PIDController(4, 0, 0.2);
        private Pose2d start;
        private Translation2d velocity;
        private double omega;

        Controller(double targetMeters, Rotation2d targetHeading) {
            if (!Double.isFinite(targetMeters) || targetMeters <= 0) {
                throw new IllegalArgumentException("Wall gap must be finite and positive");
            }
            range.setSetpoint(targetMeters);
            range.setTolerance(0.01);
            lateral.setSetpoint(0);
            lateral.setTolerance(0.02);
            heading.setSetpoint(targetHeading.getRadians());
            heading.enableContinuousInput(-Math.PI, Math.PI);
            heading.setTolerance(Math.toRadians(1));
        }

        void reset(Pose2d pose, ChassisSpeeds speeds) {
            invalidSinceUs = -1;
            start = pose;
            // Robot axes coincide with the fixed approach axes at handoff.
            velocity = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
            omega = speeds.omegaRadiansPerSecond;
            range.reset();
            lateral.reset();
            heading.reset();
        }

        boolean shouldStop(boolean freshFrame, double gap, long nowUs) {
            if (!freshFrame) return true;
            if (Double.isFinite(gap)) {
                invalidSinceUs = -1;
                return false;
            }
            if (invalidSinceUs < 0) invalidSinceUs = nowUs;
            return nowUs - invalidSinceUs > INVALID_GRACE_US;
        }

        ChassisSpeeds calculate(Pose2d pose, double gap, double elapsed) {
            var local = pose.relativeTo(start);
            // Positive forward motion decreases the measured gap.
            // Freeze only the forward request during a dropout. Never feed NaN to the PID.
            double vx = Double.isFinite(gap)
                ? MathUtil.clamp(-range.calculate(gap), -0.4, 1.0)
                : velocity.getX();
            double vy = MathUtil.clamp(lateral.calculate(local.getY()), -0.6, 0.6);
            double turn = MathUtil.clamp(heading.calculate(pose.getRotation().getRadians()), -2, 2);
            double dt = MathUtil.clamp(elapsed, 0, 0.04);
            velocity = MathUtil.slewRateLimit(velocity, new Translation2d(vx, vy), dt, MAX_ACCEL);
            omega += MathUtil.clamp(turn - omega, -MAX_ALPHA * dt, MAX_ALPHA * dt);
            return ChassisSpeeds.fromFieldRelativeSpeeds(
                velocity.getX(), velocity.getY(), omega, local.getRotation());
        }

        boolean atTarget(ChassisSpeeds speeds) {
            return range.atSetpoint() && lateral.atSetpoint() && heading.atSetpoint()
                && Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.05
                && Math.abs(speeds.omegaRadiansPerSecond) < Math.toRadians(5);
        }
    }
}
