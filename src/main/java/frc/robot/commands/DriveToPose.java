package frc.robot.commands;

import java.util.Objects;
import java.util.Optional;
import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;

/** Drive to a field pose, optionally using LaserCAN for the final forward gap. */
public class DriveToPose extends Command {
    public enum DrivePhase { APPROACH, PRECISION, SETTLING }
    public enum DriveResult {
        RUNNING, SUCCESS, NO_TARGET, TIMEOUT, SETTLE_TIMEOUT,
        LASER_UNAVAILABLE, LASER_LOST, INTERRUPTED
    }

    private final CommandSwerveDrivetrain drivetrain;
    private final Supplier<Optional<Pose2d>> goalSupplier;
    private final PoseDriveController controller;
    private final SwerveRequest.RobotCentric drive = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.Velocity);

    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal) {
        this(drivetrain, () -> Optional.of(goal));
    }

    public DriveToPose(CommandSwerveDrivetrain drivetrain, Pose2d goal, LaserAlignmentConfig laser) {
        this(drivetrain, () -> Optional.of(goal), laser);
    }

    protected DriveToPose(CommandSwerveDrivetrain drivetrain, Supplier<Optional<Pose2d>> goalSupplier) {
        this(drivetrain, goalSupplier, Optional.empty());
    }

    protected DriveToPose(CommandSwerveDrivetrain drivetrain, Supplier<Optional<Pose2d>> goalSupplier,
                          LaserAlignmentConfig laser) {
        this(drivetrain, goalSupplier, Optional.of(laser));
    }

    private DriveToPose(CommandSwerveDrivetrain drivetrain, Supplier<Optional<Pose2d>> goalSupplier,
                        Optional<LaserAlignmentConfig> laser) {
        this.drivetrain = drivetrain;
        this.goalSupplier = Objects.requireNonNull(goalSupplier);
        controller = new PoseDriveController(laser);
        // LaserCAN is a read-only input. Only this command writes the drivetrain.
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        var state = drivetrain.getState();
        controller.reset(goalSupplier.get(), state.Pose, state.Speeds, Timer.getFPGATimestamp());
        if (isFinished()) stop();
    }

    @Override
    public void execute() {
        var state = drivetrain.getState();
        ChassisSpeeds speeds = controller.calculate(state.Pose, state.Speeds, Timer.getFPGATimestamp());
        drivetrain.setControl(drive.withVelocityX(speeds.vxMetersPerSecond)
            .withVelocityY(speeds.vyMetersPerSecond)
            .withRotationalRate(speeds.omegaRadiansPerSecond));
    }

    public DrivePhase getPhase() {
        return controller.getPhase();
    }

    public DriveResult getResult() {
        return controller.getResult();
    }

    /** Latched outcome of this run. Only success authorizes a follow-up scoring step. */
    public boolean isAligned() {
        return getResult() == DriveResult.SUCCESS;
    }

    @Override
    public boolean isFinished() {
        return getResult() != DriveResult.RUNNING;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) controller.interrupt();
        stop();
    }

    private void stop() {
        drivetrain.setControl(drive.withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }
}
