package frc.robot.commands;

import java.util.Optional;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Drive to a fixed field pose using the drivetrain's fused pose estimate. */
public class DriveToPose extends Command {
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
        3, 0, 0, new TrapezoidProfile.Constraints(MAX_SPEED, PROFILE_MAX_ACCEL));
    private final ProfiledPIDController heading = new ProfiledPIDController(
        4, 0, 0.5, new TrapezoidProfile.Constraints(MAX_OMEGA, MAX_ALPHA));
    private final Debouncer settled = new Debouncer(0.15);

    private Pose2d goal;
    private Translation2d fieldVelocity;
    private double omega;
    private double lastTime;
    private boolean finished;

    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
        this(drivetrain, () -> Optional.of(goal));
    }

    protected DriveToPose(CommandSwerveDrivetrain drivetrain,
                          Supplier<Optional<Pose2d>> goalSupplier) {
        this.drivetrain = drivetrain;
        this.goalSupplier = goalSupplier;
        translation.setTolerance(DISTANCE_TOLERANCE);
        heading.enableContinuousInput(-Math.PI, Math.PI);
        heading.setTolerance(Math.toRadians(1));
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        finished = false;
        settled.calculate(false);

        // Select once per press. A missing target holds the drivetrain stopped.
        goal = goalSupplier.get().orElse(null);
        if (goal == null) {
            stop();
            return;
        }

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
        heading.reset(pose.getRotation().getRadians());
        heading.setGoal(goal.getRotation().getRadians());
    }

    @Override
    public void execute() {
        if (goal == null) {
            stop();
            return;
        }

        var state = drivetrain.getState();
        var pose = state.Pose;
        var error = goal.getTranslation().minus(pose.getTranslation());
        double distance = error.getNorm();

        double feedback = translation.calculate(distance);
        double speed = MathUtil.clamp(
            -translation.getSetpoint().velocity - feedback, 0, MAX_SPEED);
        double brakingSpeed = Math.sqrt(2 * 0.8 * MAX_ACCEL * distance);
        var desired = distance >= DISTANCE_TOLERANCE
            ? error.times(Math.min(speed, brakingSpeed) / distance)
            : new Translation2d();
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

    @Override
    public boolean isFinished() {
        return finished;
    }

    @Override
    public void end(boolean interrupted) {
        stop();
    }

    private void stop() {
        drivetrain.setControl(drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }
}
