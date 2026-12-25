// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Joule;
import static edu.wpi.first.units.Units.MetersPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.fasterxml.jackson.databind.jsonFormatVisitors.JsonAnyFormatVisitor;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.LaserCan.LaserCanSimulation;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import frc.robot.commands.FollowMe;
import frc.robot.commands.LaserAlignmentConfig;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.HeadingControllerConstants;
import frc.robot.constants.LimelightConstants;
import frc.robot.commands.DriveToPose;
import frc.robot.commands.DriveToPose.DriveResult;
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
        DriveConstants.writeConstantsDashboard();
        LimelightConstants.writeConstantsDashboard();
        HeadingControllerConstants.writeConstantsDashboard();
        configureBindings();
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

        // A and B retain pose-only alignment. See PRECISION_ALIGNMENT.md for sensor setup.
        joystick.button(1).whileTrue(new DriveToTag(drivetrain, 20, 1.5));
        var visible = new DriveToVisibleTag(drivetrain, vision, 1.5);
        // Keep the stopped drivetrain reserved until release on a missed acquisition.
        joystick.button(2).whileTrue(visible.andThen(
                Commands.idle(drivetrain).onlyIf(() -> visible.getResult() == DriveResult.NO_TARGET)));

        if (RobotBase.isSimulation()) configureLaserSimulation();

        // The set field centric forward
        joystick.button(5).onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        joystick.button(6).onTrue(drivetrain.runOnce(drivetrain::setSlow));
        joystick.button(6).onFalse(drivetrain.runOnce(drivetrain::setFast));

        // Reset the robot pose to (0,0,0) 
        joystick.button(7).onTrue(Commands.runOnce(() -> {
            if (RobotBase.isSimulation()) {
                drivetrain.resetSimulationPose(new Pose2d());
            } else {
                drivetrain.resetPose(new Pose2d());
            }
            drivetrain.resetHeadingControl();
        }));


        joystick.button(8).onTrue(new InstantCommand(()->updateConstants()));


        drivetrain.registerTelemetry(logger::telemeterize);
    }

    private boolean simulateSideWall;

    private void configureLaserSimulation() {
        var tag = PhotonVisionSubsystem.kTagLayout.getTagPose(20).orElseThrow().toPose2d();
        var mount = new Transform2d(0.35, 0, Rotation2d.kZero);
        var sim = new LaserCanSimulation(mount);
        var alignment = new LaserAlignmentConfig(laserCan, 0.15, 0.40, 0.005, 0.25);
        double standoff = mount.getX() + alignment.targetDistance();
        var hub = new DriveToTag(drivetrain, 20, standoff, alignment);

        // At the untagged wall along Y = 0, point down the field's negative Y axis.
        var facingWall = Rotation2d.fromDegrees(-90);
        var sideWall = new DriveToPose(drivetrain, new Pose2d(8, standoff, facingWall), alignment);
        SmartDashboard.setDefaultBoolean("LaserCAN/Sim/SideWall", false);
        var precision = Commands.either(sideWall, hub, () -> simulateSideWall);

        laserCan.setSimDistanceSupplier(() -> {
            DriveToPose selected = simulateSideWall ? sideWall : hub;
            boolean idle = !precision.isScheduled() && selected.getResult() == DriveResult.RUNNING;
            SmartDashboard.putString("LaserCAN/Sim/Phase", idle ? "IDLE" : selected.getPhase().name());
            SmartDashboard.putString("LaserCAN/Sim/Result", idle ? "IDLE" : selected.getResult().name());
            return sim.sample(drivetrain.getSimulatedGroundTruthPose(), Timer.getFPGATimestamp());
        });
        joystick.x().whileTrue(precision);

        // Read the selection only on reset so a dashboard change cannot switch goals mid-drive.
        var hubStart = tag.transformBy(new Transform2d(2.0, -0.20, Rotation2d.kPi));
        var sideStart = new Pose2d(8, 2, facingWall);
        joystick.y().onTrue(drivetrain.runOnce(() -> {
            simulateSideWall = SmartDashboard.getBoolean("LaserCAN/Sim/SideWall", false);
            drivetrain.resetSimulationPose(simulateSideWall ? sideStart : hubStart);
            drivetrain.resetHeadingControl();
            sim.reset();
        }));
    }

    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var drive = new SwerveRequest.FieldCentric()
                .withDriveRequestType(DriveRequestType.Velocity);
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

    private void updateConstants() {
        drivetrain.updateHeadingConstants();
        drivetrain.updateDriveConstants();
        
    }   
}
