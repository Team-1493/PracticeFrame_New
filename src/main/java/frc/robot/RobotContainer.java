// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.constants.ArmConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.ArmSystem;
import frc.robot.subsystems.ArmSystem.Preset;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LaserCanSubsystem;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import frc.robot.commands.FollowMe;
import frc.robot.commands.DriveToTag;
import frc.robot.commands.DriveToVisibleTag;

public class RobotContainer {

    private final Telemetry logger = new Telemetry(TunerConstants.kSpeedAt12Volts.in(MetersPerSecond));

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final LaserCanSubsystem laserCan = new LaserCanSubsystem();
    private final PhotonVisionSubsystem vision = new PhotonVisionSubsystem(drivetrain, drivetrain::addVisionMeasurement);
    private final FollowMe followMeCommand = new FollowMe(drivetrain, vision);

    public RobotContainer() {
        ConstantValues.getInstance();
        configureBindings();
        if (RobotBase.isSimulation() || Double.isFinite(ArmConstants.MAGNET_OFFSET_ROTATIONS)) {
            configureArm(new ArmSystem());
        } else {
            DriverStation.reportWarning("Arm disabled until CANcoder offset is set", false);
        }
    }

    private void configureArm(ArmSystem arm) {
        var operator = new CommandXboxController(1);
        var enabled = RobotModeTriggers.teleop().and(operator.getHID()::isConnected).and(operator.b().negate());
        operator.povDown().onTrue(arm.hold(Preset.BOTTOM, operator.rightBumper()).onlyWhile(enabled).onlyIf(enabled));
        operator.povRight().onTrue(arm.hold(Preset.HORIZONTAL).onlyWhile(enabled).onlyIf(enabled));
        operator.povLeft().onTrue(arm.hold(Preset.SIXTY).onlyWhile(enabled).onlyIf(enabled));
        operator.povUp().onTrue(arm.hold(Preset.TOP).onlyWhile(enabled).onlyIf(enabled));
    }

    private void configureBindings() {
        // WPILib axes are forward, left, and counterclockwise positive.
        drivetrain.configureDefaultCommand(
                () -> -joystick.getLeftY(), () -> -joystick.getLeftX(), () -> -joystick.getRightX());

        joystick.povUp().onTrue(drivetrain.snapToHeading(0));
        joystick.povLeft().onTrue(drivetrain.snapToHeading(90));
        joystick.povDown().onTrue(drivetrain.snapToHeading(180));
        joystick.povRight().onTrue(drivetrain.snapToHeading(270));

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
                drivetrain.applyRequest(() -> idle).ignoringDisable(true));

        // Camera test bindings. Uncomment the command you want to test.
        // A approaches tag 20. B and Start approach the largest visible front tag.
        // joystick.a().whileTrue(new DriveToTag(drivetrain, 20, 1.0));
        // joystick.b().whileTrue(new DriveToVisibleTag(drivetrain, vision, 1.5));
        // joystick.start().whileTrue(new DriveToVisibleTag(drivetrain, vision, 1.0));
        // joystick.y().whileTrue(followMeCommand);

        // The default command reacquires the new heading after field-centric reseeding.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
        joystick.button(7).onTrue(Commands.runOnce(() -> {
            if (RobotBase.isSimulation()) {
                drivetrain.resetSimulationPose(new Pose2d());
            } else {
                drivetrain.resetPose(new Pose2d());
            }
            drivetrain.resetHeadingControl();
        }));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var drive = new SwerveRequest.FieldCentric()
                .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
                // Reset our field centric heading to match the robot
                // facing away from our alliance station wall (0 deg).
                drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
                // Then slowly drive forward (away from us) for 5 seconds.
                drivetrain.applyRequest(() -> drive.withVelocityX(0.5)
                        .withVelocityY(0)
                        .withRotationalRate(0))
                        .withTimeout(5.0),
                // Finally idle for the rest of auton
                drivetrain.applyRequest(() -> idle));
    }
}
