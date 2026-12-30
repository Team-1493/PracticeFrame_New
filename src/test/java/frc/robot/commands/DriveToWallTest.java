package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.LaserCan.LaserCanFrameMonitor;

class DriveToWallTest {
    private final DriveToWall.Controller controller = new DriveToWall.Controller(0.25, Rotation2d.fromDegrees(90));
    private final Pose2d start = new Pose2d(1, 2, Rotation2d.fromDegrees(90));

    @Test
    void turnsToRequestedFieldHeadingAcrossAngleWrap() {
        var target = Rotation2d.fromDegrees(-179);
        var control = new DriveToWall.Controller(0.25, target);
        var initial = new Pose2d(1, 2, Rotation2d.fromDegrees(179));
        var stopped = new ChassisSpeeds();
        control.reset(initial, stopped);
        assertTrue(control.calculate(initial, 0.25, 0.02).omegaRadiansPerSecond > 0);
        assertFalse(control.atTarget(stopped));
        control.calculate(new Pose2d(1, 2, target), 0.25, 0.02);
        assertTrue(control.atTarget(stopped));
    }

    @Test
    void invalidReturnsHoldForwardSpeedWhileCorrectingDriftAndRecover() {
        controller.reset(start, new ChassisSpeeds(0.4, 0, 0));
        var before = controller.calculate(start, 0.6, 0.02);
        var drifted = new Pose2d(0.9, 2.3, Rotation2d.fromDegrees(95));
        for (long us = 0; us <= 100_000; us += 20_000) {
            assertFalse(controller.shouldStop(true, Double.NaN, us));
            var robot = controller.calculate(drifted, Double.NaN, 0.02);
            var local = ChassisSpeeds.fromRobotRelativeSpeeds(robot, drifted.relativeTo(start).getRotation());
            assertEquals(before.vxMetersPerSecond, local.vxMetersPerSecond, 1e-9);
            assertTrue(local.vyMetersPerSecond < 0);
            assertTrue(local.omegaRadiansPerSecond < 0);
        }
        assertFalse(controller.shouldStop(true, 0.25, 120_000));
        assertTrue(controller.calculate(start, 0.25, 0.02).vxMetersPerSecond < before.vxMetersPerSecond);
        assertFalse(controller.shouldStop(true, Double.NaN, 140_000));
    }

    @Test
    void invalidTimeoutResetsOnReschedule() {
        controller.reset(start, new ChassisSpeeds());
        assertFalse(controller.shouldStop(true, Double.NaN, 0));
        assertFalse(controller.shouldStop(true, Double.NaN, 100_000));
        assertTrue(controller.shouldStop(true, Double.NaN, 100_001));
        controller.reset(start, new ChassisSpeeds());
        assertFalse(controller.shouldStop(true, Double.NaN, 200_000));
    }

    @Test
    void staleFrameStopsEvenDuringGracePeriod() {
        controller.reset(start, new ChassisSpeeds());
        assertFalse(controller.shouldStop(LaserCanFrameMonitor.isRecent(10, 110), Double.NaN, 110_000));
        assertTrue(controller.shouldStop(LaserCanFrameMonitor.isRecent(10, 111), Double.NaN, 111_000));
    }

    @Test
    void startsFromMeasuredMotionAndRequiresRest() {
        var moving = new ChassisSpeeds(0.8, -0.3, 1);
        controller.reset(start, moving);
        var output = controller.calculate(start, 0.25, 0.02);
        assertTrue(output.vxMetersPerSecond > 0.7);
        assertTrue(output.vyMetersPerSecond < -0.2);
        assertEquals(0.88, output.omegaRadiansPerSecond, 1e-6);
        assertFalse(controller.atTarget(moving));
        controller.reset(start, new ChassisSpeeds());
        controller.calculate(start, 0.25, 0.02);
        assertTrue(controller.atTarget(new ChassisSpeeds()));
    }

    @Test
    void correctsGapInBothDirections() {
        controller.reset(start, new ChassisSpeeds());
        assertTrue(controller.calculate(start, 0.5, 0.02).vxMetersPerSecond > 0);
        controller.reset(start, new ChassisSpeeds());
        assertTrue(controller.calculate(start, 0.2, 0.02).vxMetersPerSecond < 0);
    }

    @Test
    void correctsDriftRelativeToStartingHeading() {
        controller.reset(start, new ChassisSpeeds());
        var pose = new Pose2d(0.9, 2.3, Rotation2d.fromDegrees(95));
        var output = controller.calculate(pose, 0.25, 0.02);
        assertTrue(output.vyMetersPerSecond < 0);
        assertTrue(output.omegaRadiansPerSecond < 0);
        assertFalse(controller.atTarget(new ChassisSpeeds()));
    }
}
