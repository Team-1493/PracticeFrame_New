package frc.robot.commands;

import static frc.robot.commands.DriveToPose.DriveResult.*;
import static org.junit.jupiter.api.Assertions.*;

import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.DriveToPose.DrivePhase;
import frc.robot.subsystems.LaserCanSimulation;
import frc.robot.subsystems.LaserCanSubsystem;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

/** Run the tag approach through the actual mock sensor and controller at 20 ms. */
class LaserAlignmentSimulationTest {
    private final LaserCanSubsystem sensor = new LaserCanSubsystem();
    private final PoseDriveController control = new PoseDriveController(Optional.of(
        new LaserAlignmentConfig(sensor, 0.15, 0.40, 0.005, 0.25)));
    private final Pose2d tag = PhotonVisionSubsystem.kTagLayout.getTagPose(20).orElseThrow().toPose2d();
    private final LaserCanSimulation sim = new LaserCanSimulation(tag, new Transform2d(0.35, 0, Rotation2d.kZero));
    private Pose2d truth = tag.transformBy(new Transform2d(2, -0.20, Rotation2d.kPi));
    private double now;

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void cleanUp() {
        SmartDashboard.putNumber("LaserCAN/Sim/WallOffsetMeters", 0);
        SmartDashboard.putBoolean("LaserCAN/Sim/Disconnected", false);
        CommandScheduler.getInstance().unregisterSubsystem(sensor);
        sensor.close();
    }

    private void runApproach(boolean disconnectAfterHandoff) {
        sensor.setSimDistanceSupplier(() -> sim.sample(truth, now));
        var speeds = new ChassisSpeeds();
        control.reset(DriveToTag.goalForTag(20, 0.50), truth, speeds, 0);
        for (int i = 1; i <= 250 && control.getResult() == RUNNING; i++) {
            now = i * 0.02;
            if (disconnectAfterHandoff && control.getPhase() == DrivePhase.PRECISION) {
                SmartDashboard.putBoolean("LaserCAN/Sim/Disconnected", true);
            }
            sensor.periodic();
            speeds = control.calculate(truth, speeds, now);
            truth = truth.exp(new Twist2d(speeds.vxMetersPerSecond * 0.02,
                speeds.vyMetersPerSecond * 0.02, speeds.omegaRadiansPerSecond * 0.02));
        }
        assertEquals(0, speeds.vxMetersPerSecond);
        assertEquals(0, speeds.vyMetersPerSecond);
        assertEquals(0, speeds.omegaRadiansPerSecond);
    }

    @Test
    void nominalWall() {
        runApproach(false);
        assertEquals(SUCCESS, control.getResult());
        assertEquals(3.50, truth.getX(), 0.005);
        assertEquals(4, truth.getY(), 0.015);
        assertEquals(0.15, sensor.getFreshDistanceMeters(), 0.005);
    }

    @Test
    void closerWallMovesStoppingPointWithNoChangeToFieldGoal() {
        SmartDashboard.putNumber("LaserCAN/Sim/WallOffsetMeters", 0.04);
        runApproach(false);
        assertEquals(SUCCESS, control.getResult());
        assertEquals(3.46, truth.getX(), 0.005);
        assertEquals(0.15, sensor.getFreshDistanceMeters(), 0.005);
    }

    @Test
    void disconnectedAtStart() {
        SmartDashboard.putBoolean("LaserCAN/Sim/Disconnected", true);
        runApproach(false);
        assertEquals(LASER_UNAVAILABLE, control.getResult());
        assertTrue(truth.getX() < 3.15);
    }

    @Test
    void disconnectedInPrecision() {
        runApproach(true);
        assertEquals(LASER_LOST, control.getResult());
        assertTrue(Double.isNaN(sensor.getFreshDistanceMeters()));
    }
}
