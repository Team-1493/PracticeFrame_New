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
//import frc.robot.subsystems.LaserCanSubsystem;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;
import frc.robot.commands.FollowMe;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.HeadingControllerConstants;
import frc.robot.constants.LimelightConstants;
import frc.robot.commands.DriveToTag;
import frc.robot.commands.DriveToVisibleTag;
import frc.robot.commands.DriveToPose;
import frc.robot.subsystems.LaserCan.LaserCanSim.*;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;


public class RobotContainer {

    private final Telemetry logger = new Telemetry(TunerConstants.kSpeedAt12Volts.in(MetersPerSecond));

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final LaserCanSubsystem laserCan = new LaserCanSubsystem();
    private final PhotonVisionSubsystem vision = new PhotonVisionSubsystem(drivetrain, drivetrain::addVisionMeasurement);
    private final FollowMe followMeCommand = new FollowMe(drivetrain, vision);
    private final DriveToPose driveToPose = new DriveToPose(drivetrain, null);

    public RobotContainer() {
        DriveConstants.writeConstantsDashboard();
        LimelightConstants.writeConstantsDashboard();
        HeadingControllerConstants.writeConstantsDashboard();
        if (RobotBase.isSimulation()) configureLaserSimulation();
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

        // Camera test bindings. Uncomment the command you want to test.
        // A approaches tag 20. B and Start approach the largest visible front tag.
         joystick.button(1).whileTrue(new DriveToTag(drivetrain, 20, .8));
         joystick.button(2).whileTrue(new DriveToVisibleTag(drivetrain, vision, .8));

        // joystick.y().whileTrue(followMeCommand);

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



    private void configureLaserSimulation() {
        // The sensor faces forward, 35 cm ahead of the robot center.
        var mount = new Transform2d(0.35, 0, Rotation2d.kZero);
        var sim = new LaserCanSimulation(mount);
        laserCan.setSimDistanceSupplier(() ->
            sim.getDistanceMeters(drivetrain.getSimulatedGroundTruthPose()));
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
