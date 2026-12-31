package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.LaserCan.LaserCanFrameMonitor;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;
import frc.robot.subsystems.LaserCan.LaserCanSim.LaserCanSimulation;

class DriveToWallTest {
    private final Pose2d goal = new Pose2d(1, 2, Rotation2d.kCCW_90deg);
    private final ChassisSpeeds stopped = new ChassisSpeeds();
    private LaserCanSubsystem sensor;
    private PosePrecisionController controller;

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @BeforeEach
    void setUp() {
        sensor = new LaserCanSubsystem();
        controller = new PosePrecisionController(new LaserAlignmentConfig(sensor, 0.30));
        sample(0.30, true);
    }

    @AfterEach
    void close() {
        CommandScheduler.getInstance().unregisterSubsystem(sensor);
        sensor.close();
    }

    private void sample(double meters, boolean fresh) {
        sensor.setSimDistanceSupplier(() -> meters, () -> fresh);
        sensor.periodic();
    }

    @Test
    void defaultLaserConfigMatchesOriginalWallSettings() {
        assertEquals(new LaserAlignmentConfig(sensor, 0.30, 0.25, 0.01, 0.5),
            new LaserAlignmentConfig(sensor, 0.30));
    }

    @Test
    void lateralDriftLimitsLaserApproachButAllowsBackingAway() {
        var offset = new Pose2d(0.9, 2, goal.getRotation());
        var moving = new ChassisSpeeds(0.15, 0, 0);
        sample(0.6, true);
        controller.reset(goal, offset, moving, true, 0);
        var approach = controller.calculate(offset, moving, 20_000);
        assertEquals(0.125, approach.vxMetersPerSecond, 1e-9);
        assertTrue(approach.vyMetersPerSecond < 0);

        sample(0.1, true);
        var reverse = new ChassisSpeeds(-0.15, 0, 0);
        controller.reset(goal, offset, reverse, true, 0);
        assertTrue(controller.calculate(offset, reverse, 20_000).vxMetersPerSecond < -0.15);
    }

    @Test
    void invalidReturnsHoldForwardSpeedWhileCorrectingDriftAndRecover() {
        sample(0.6, true);
        var moving = new ChassisSpeeds(0.3, 0, 0);
        controller.reset(goal, goal, moving, true, 0);
        var before = controller.calculate(goal, moving, 20_000);
        var drifted = new Pose2d(0.9, 2.3, Rotation2d.fromDegrees(95));
        sample(Double.NaN, true);
        for (long us = 40_000; us <= 140_000; us += 20_000) {
            var robot = controller.calculate(drifted, moving, us);
            var local = ChassisSpeeds.fromRobotRelativeSpeeds(robot, drifted.relativeTo(goal).getRotation());
            assertEquals(before.vxMetersPerSecond, local.vxMetersPerSecond, 1e-9);
            assertTrue(local.vyMetersPerSecond < 0);
            assertTrue(local.omegaRadiansPerSecond < 0);
            assertFalse(controller.failed());
            assertFalse(controller.settled());
        }
        sample(0.30, true);
        assertTrue(controller.calculate(goal, moving, 160_000).vxMetersPerSecond < before.vxMetersPerSecond);
        sample(Double.NaN, true);
        controller.calculate(goal, moving, 180_000);
        assertFalse(controller.failed());
    }

    @Test
    void invalidTimeoutResetsOnReschedule() {
        sample(Double.NaN, true);
        controller.reset(goal, goal, stopped, true, 0);
        controller.calculate(goal, stopped, 100_000);
        assertFalse(controller.failed());
        controller.calculate(goal, stopped, 100_001);
        assertTrue(controller.failed());
        controller.reset(goal, goal, stopped, true, 200_000);
        assertFalse(controller.failed());
    }

    @Test
    void staleFrameStopsEvenDuringGracePeriod() {
        controller.reset(goal, goal, stopped, true, 0);
        sample(Double.NaN, LaserCanFrameMonitor.isRecent(10, 110));
        controller.calculate(goal, stopped, 110_000);
        assertFalse(controller.failed());
        sample(Double.NaN, LaserCanFrameMonitor.isRecent(10, 111));
        assertEquals(0, controller.calculate(goal, stopped, 111_000).vxMetersPerSecond);
        assertTrue(controller.failed());
    }

    @Test
    void requiresAlignmentAndLowSpeedThenLatchesLaserDespitePoseDrift() {
        var near = new Pose2d(1, 1.8, goal.getRotation());
        var sideways = new Pose2d(0.95, 1.8, goal.getRotation());
        sample(0.50, true);
        controller.reset(goal, sideways, stopped, false, 0);
        var output = controller.calculate(sideways, stopped, 20_000);
        assertTrue(output.vyMetersPerSecond < 0);
        assertEquals(0, output.vxMetersPerSecond, 1e-9);
        assertFalse(controller.usingLaser());
        controller.calculate(new Pose2d(1, 1.8, Rotation2d.fromDegrees(95)), stopped, 40_000);
        assertFalse(controller.usingLaser());
        controller.calculate(near, new ChassisSpeeds(0.6, 0, 0), 60_000);
        assertFalse(controller.usingLaser());
        controller.calculate(near, stopped, 80_000);
        assertTrue(controller.usingLaser());
        controller.calculate(new Pose2d(1, 1.6, goal.getRotation()), stopped, 100_000);
        assertTrue(controller.usingLaser());
    }

    @Test
    void missingOrImplausibleWallCannotCompleteOnOdometry() {
        sample(Double.NaN, true);
        controller.reset(goal, goal, stopped, false, 0);
        controller.calculate(goal, stopped, 20_000);
        assertFalse(controller.usingLaser());
        controller.calculate(goal, stopped, 180_000);
        assertTrue(controller.failed());
        assertFalse(controller.settled());
        sample(1.1, true);
        controller.reset(goal, goal, stopped, false, 200_000);
        assertEquals(0, controller.calculate(goal, stopped, 220_000).vxMetersPerSecond);
        assertTrue(controller.failed());
        assertFalse(controller.usingLaser());
    }

    @Test
    void correctsGapInBothDirectionsAndRequiresRest() {
        sample(0.40, true);
        controller.reset(goal, goal, stopped, false, 0);
        assertTrue(controller.calculate(goal, stopped, 20_000).vxMetersPerSecond > 0);
        sample(0.25, true);
        controller.reset(goal, goal, stopped, false, 0);
        assertTrue(controller.calculate(goal, stopped, 20_000).vxMetersPerSecond < 0);
        sample(0.30, true);
        controller.reset(goal, goal, stopped, false, 0);
        for (int i = 1; i <= 12; i++) {
            controller.calculate(goal, new ChassisSpeeds(0.2, 0, 0), i * 20_000L);
        }
        assertFalse(controller.settled());
    }

    @Test
    void badSampleRestartsSettlingInterval() {
        controller.reset(goal, goal, stopped, false, 0);
        controller.calculate(goal, stopped, 20_000);
        controller.calculate(goal, stopped, 160_000);
        assertFalse(controller.settled());
        sample(Double.NaN, true);
        controller.calculate(goal, stopped, 180_000);
        assertFalse(controller.settled());
        sample(0.30, true);
        controller.calculate(goal, stopped, 200_000);
        controller.calculate(goal, stopped, 340_000);
        assertFalse(controller.settled());
        controller.calculate(goal, stopped, 360_000);
        assertTrue(controller.settled());
    }

    @Test
    void rotatedApproachAlignsBeforeAcquiringWallAndCorrectsOvershoot() {
        var pose = new Pose2d(1.12, 2.05, Rotation2d.fromDegrees(72));
        var speeds = new ChassisSpeeds(0.12, -0.08, 0.15);
        controller.reset(goal, pose, speeds, false, 0);
        for (int i = 1; i <= 200 && !controller.settled(); i++) {
            sample(0.3 + goal.getY() - pose.getY(), true);
            speeds = controller.calculate(pose, speeds, i * 20_000L);
            assertFalse(controller.failed());
            if (!controller.usingLaser()) assertFalse(controller.settled());
            pose = pose.exp(speeds.toTwist2d(0.02));
        }
        assertTrue(controller.usingLaser());
        assertTrue(controller.settled());
        assertEquals(goal.getY(), pose.getY(), 0.01);
        assertEquals(goal.getX(), pose.getX(), 0.0254);
        assertEquals(90, pose.getRotation().getDegrees(), 1);
    }

    @Test
    void blueHubApproachUsesMeasuredWallEvenWithPoseBias() {
        var simulation = new LaserCanSimulation(new Transform2d(0.35, 0, Rotation2d.kZero));
        var target = new Pose2d(3.372, 4.035, Rotation2d.kZero);
        var path = DriveToPose.approachPath(new Pose2d(1, 4, Rotation2d.kZero), stopped, target, true);
        var end = path.getGoalEndState();
        var estimate = new Pose2d(path.getWaypoints().get(1).anchor(), end.rotation());
        var speeds = new ChassisSpeeds(end.velocityMPS(), 0, 0);
        controller.reset(target, estimate, speeds, false, 0);
        boolean sawPoseControl = false;
        for (int i = 1; i <= 200 && !controller.settled(); i++) {
            // Robot is 6 cm closer to the wall than the fused pose indicates.
            var truth = new Pose2d(estimate.getX() + 0.06, estimate.getY(), estimate.getRotation());
            double gap = simulation.sample(truth, i * 0.02);
            sample(gap, simulation.hasFreshFrame());
            var next = controller.calculate(estimate, speeds, i * 20_000L);
            assertFalse(controller.failed());
            if (!controller.usingLaser()) sawPoseControl = true;
            else assertTrue(Math.abs(next.vxMetersPerSecond) <= 0.500001);
            assertEquals(speeds.vxMetersPerSecond, next.vxMetersPerSecond, 0.120001);
            speeds = next;
            estimate = estimate.exp(speeds.toTwist2d(0.02));
        }
        assertTrue(sawPoseControl);
        assertTrue(controller.usingLaser());
        assertTrue(controller.settled());
        assertEquals(target.getX() - 0.06, estimate.getX(), 0.01);
    }
}
