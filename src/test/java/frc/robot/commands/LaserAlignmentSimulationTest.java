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
import frc.robot.subsystems.LaserCan.LaserCanSimulation;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;
import frc.robot.subsystems.vision.PhotonVisionSubsystem;

/** Run approaches through the actual mock sensor and controller at 20 ms. */
class LaserAlignmentSimulationTest {
    private final LaserCanSubsystem sensor = new LaserCanSubsystem();
    private final PoseDriveController control = new PoseDriveController(Optional.of(
        new LaserAlignmentConfig(sensor, 0.15, 0.40, 0.005, 0.25)));
    private final LaserCanSimulation sim = new LaserCanSimulation(new Transform2d(0.35, 0, Rotation2d.kZero));
    private Pose2d truth;
    private double now;
    private double minHandoffVx;
    private double transferDeltaVx;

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
        runApproach(disconnectAfterHandoff, 1.0);
    }

    private void runApproach(boolean disconnectAfterHandoff, double response) {
        var tag = PhotonVisionSubsystem.kTagLayout.getTagPose(20).orElseThrow().toPose2d();
        truth = tag.transformBy(new Transform2d(2, -0.20, Rotation2d.kPi));
        runApproach(DriveToTag.goalForTag(20, 0.50).orElseThrow(), disconnectAfterHandoff, response);
    }

    private void runApproach(Pose2d goal, boolean disconnectAfterHandoff, double response) {
        sensor.setSimDistanceSupplier(() -> sim.sample(truth, now));
        minHandoffVx = Double.POSITIVE_INFINITY;
        transferDeltaVx = Double.NaN;
        var measured = new ChassisSpeeds();
        var speeds = new ChassisSpeeds();
        control.reset(Optional.of(goal), truth, speeds, 0);
        for (int i = 1; i <= 250 && control.getResult() == RUNNING; i++) {
            now = i * 0.02;
            if (disconnectAfterHandoff && control.getPhase() == DrivePhase.PRECISION) {
                SmartDashboard.putBoolean("LaserCAN/Sim/Disconnected", true);
            }
            sensor.periodic();
            var previousPhase = control.getPhase();
            double previousVx = speeds.vxMetersPerSecond;
            speeds = control.calculate(truth, measured, now);
            if (truth.getX() >= 3.04 && truth.getX() <= 3.15) {
                minHandoffVx = Math.min(minHandoffVx, speeds.vxMetersPerSecond);
            }
            if (previousPhase == DrivePhase.APPROACH && control.getPhase() == DrivePhase.PRECISION) {
                transferDeltaVx = Math.abs(speeds.vxMetersPerSecond - previousVx);
                assertTrue(Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond) <= 0.25);
            }
            // First-order response allows measured velocity to lag the command.
            measured.vxMetersPerSecond += response * (speeds.vxMetersPerSecond - measured.vxMetersPerSecond);
            measured.vyMetersPerSecond += response * (speeds.vyMetersPerSecond - measured.vyMetersPerSecond);
            measured.omegaRadiansPerSecond = speeds.omegaRadiansPerSecond;
            truth = truth.exp(new Twist2d(measured.vxMetersPerSecond * 0.02,
                measured.vyMetersPerSecond * 0.02, measured.omegaRadiansPerSecond * 0.02));
        }
        assertEquals(0, speeds.vxMetersPerSecond);
        assertEquals(0, speeds.vyMetersPerSecond);
        assertEquals(0, speeds.omegaRadiansPerSecond);
    }

    @Test
    void nominalWall() {
        runApproach(false);
        assertEquals(SUCCESS, control.getResult());
        assertTrue(minHandoffVx > 0.20);
        assertTrue(transferDeltaVx < 0.03);
        assertEquals(3.522, truth.getX(), 0.005);
        assertEquals(4, truth.getY(), 0.015);
        assertEquals(0.15, sensor.getFreshDistanceMeters(), 0.005);
    }

    @Test
    void approachSideWallUsingOnlyAFieldPoseAndLaserCan() {
        var heading = Rotation2d.fromDegrees(-90);
        truth = new Pose2d(8, 2, heading);
        runApproach(new Pose2d(8, 0.50, heading), false, 1.0);
        assertEquals(SUCCESS, control.getResult());
        assertEquals(0.50, truth.getY(), 0.005);
        assertEquals(0.15, sensor.getFreshDistanceMeters(), 0.005);
    }

    @Test
    void rollingHandoffWithDrivetrainLag() {
        runApproach(false, 0.25);
        assertEquals(SUCCESS, control.getResult());
        assertTrue(minHandoffVx > 0.20);
        assertTrue(transferDeltaVx < 0.03);
        assertEquals(3.522, truth.getX(), 0.005);
    }

    @Test
    void closerWallMovesStoppingPointWithNoChangeToFieldGoal() {
        SmartDashboard.putNumber("LaserCAN/Sim/WallOffsetMeters", 0.04);
        runApproach(false);
        assertEquals(SUCCESS, control.getResult());
        assertEquals(3.482, truth.getX(), 0.005);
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
