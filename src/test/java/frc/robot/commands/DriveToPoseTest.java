package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

class DriveToPoseTest {
    private final Pose2d start = new Pose2d(1, 2, Rotation2d.kCCW_90deg);
    private final Pose2d target = new Pose2d(4, 2, Rotation2d.kPi);

    @Test
    void movingStartUsesFieldVelocityAndLiveChassisSpeeds() {
        var path = DriveToPose.approachPath(start, new ChassisSpeeds(1, -1, 0.5), target, false);
        var points = path.getWaypoints();
        assertEquals(2, points.size());
        assertEquals(start.getTranslation(), points.get(0).anchor());
        assertEquals(target.getTranslation(), points.get(1).anchor());
        var tangent = points.get(0).nextControl().minus(points.get(0).anchor());
        assertEquals(45, tangent.getAngle().getDegrees(), 1e-6);
        assertNull(path.getIdealStartingState());
        assertTrue(path.preventFlipping);
        assertEquals(target.getRotation(), path.getGoalEndState().rotation());
    }

    @Test
    void stationaryStartPointsTowardTargetRegardlessOfYaw() {
        var path = DriveToPose.approachPath(start, new ChassisSpeeds(), target, false);
        var first = path.getWaypoints().get(0);
        assertEquals(0, first.nextControl().minus(first.anchor()).getAngle().getRadians(), 1e-6);
    }

    @Test
    void angledTagApproachEndsAlongTagNormalInBothPhases() {
        var tagGoal = new Pose2d(4, 2, Rotation2d.kCCW_90deg);
        var path = DriveToPose.approachPath(start, new ChassisSpeeds(), tagGoal, true);
        var end = path.getWaypoints().get(1);
        assertEquals(4, end.anchor().getX(), 1e-9);
        assertEquals(1.5, end.anchor().getY(), 1e-9);
        assertEquals(4, end.prevControl().getX(), 1e-9);
        assertEquals(1.25, end.prevControl().getY(), 1e-9);
        var tangent = end.anchor().minus(end.prevControl());
        assertEquals(90, tangent.getAngle().getDegrees(), 1e-6);
        var controller = new PosePrecisionController(null);
        var pose = new Pose2d(4, 1.91, Rotation2d.kZero);
        controller.reset(tagGoal, pose, new ChassisSpeeds(), false, 0);
        var output = controller.calculate(pose, new ChassisSpeeds(), 20_000);
        assertTrue(output.vyMetersPerSecond > 0);
        assertEquals(0, output.vxMetersPerSecond, 1e-9);
        assertTrue(output.omegaRadiansPerSecond > 0);
    }

    @Test
    void handoffAndControlPointRotateWithTagNormal() {
        var goal = new Pose2d(5, 3, Rotation2d.fromDegrees(-35));
        var path = DriveToPose.approachPath(start, new ChassisSpeeds(1, 0, 0), goal, true);
        assertEquals(2, path.getWaypoints().size());
        var end = path.getWaypoints().get(1);
        var offset = end.anchor().minus(goal.getTranslation()).rotateBy(goal.getRotation().unaryMinus());
        assertEquals(-0.5, offset.getX(), 1e-9);
        assertEquals(0, offset.getY(), 1e-9);
        var control = end.prevControl().minus(end.anchor()).rotateBy(goal.getRotation().unaryMinus());
        assertEquals(-0.25, control.getX(), 1e-9);
        assertEquals(0, control.getY(), 1e-9);
        assertEquals(goal.getRotation(), path.getGoalEndState().rotation());
    }

    @Test
    void alignedStartBetweenControlAndAnchorSkipsBacktracking() {
        var aligned = new Pose2d(4.75, 2, Rotation2d.kZero);
        assertTrue(DriveToPose.onFinalApproach(aligned, target, true));
        assertFalse(DriveToPose.onFinalApproach(aligned, target, false));
        assertFalse(DriveToPose.onFinalApproach(new Pose2d(4.75, 3, Rotation2d.kZero), target, true));
        assertFalse(DriveToPose.onFinalApproach(new Pose2d(6, 2, Rotation2d.kZero), target, true));
    }

    @Test
    void handoffUsesSignedGoalCoordinatesIncludingOvershoot() {
        var goal = new Pose2d(2, 3, Rotation2d.kCCW_90deg);
        assertTrue(DriveToPose.onFinalApproach(new Pose2d(2.05, 2.6, Rotation2d.kZero), goal, false));
        assertTrue(DriveToPose.onFinalApproach(new Pose2d(2.05, 3.1, Rotation2d.kZero), goal, false));
        assertFalse(DriveToPose.onFinalApproach(new Pose2d(2.15, 3, Rotation2d.kZero), goal, false));
        assertFalse(DriveToPose.onFinalApproach(new Pose2d(2, 2.4, Rotation2d.kZero), goal, false));
    }

    @Test
    void equalErrorsProduceFasterLateralCorrectionFromRest() {
        var controller = new PosePrecisionController(null);
        var pose = new Pose2d(-0.2, -0.2, Rotation2d.kZero);
        var stopped = new ChassisSpeeds();
        controller.reset(Pose2d.kZero, pose, stopped, false, 0);
        var speeds = controller.calculate(pose, stopped, 20_000);
        assertTrue(speeds.vxMetersPerSecond > 0);
        assertTrue(speeds.vyMetersPerSecond > speeds.vxMetersPerSecond);
    }

    @Test
    void forwardSpeedTapersSymmetricallyWithLateralError() {
        var controller = new PosePrecisionController(null);
        for (double offset : new double[] {0.03, 0.065, 0.10, -0.10}) {
            var pose = new Pose2d(-0.5, offset, Rotation2d.kZero);
            var speeds = new ChassisSpeeds(0.625, 0, 0);
            controller.reset(Pose2d.kZero, pose, speeds, false, 0);
            // Hold the measured offset constant while the velocity slew limit takes effect.
            for (int i = 1; i <= 10; i++) {
                var previous = speeds;
                speeds = controller.calculate(pose, speeds, i * 20_000L);
                assertTrue(Math.hypot(speeds.vxMetersPerSecond - previous.vxMetersPerSecond,
                    speeds.vyMetersPerSecond - previous.vyMetersPerSecond) <= 6.0 * 0.02 + 1e-9);
            }
            if (offset == 0.03) assertTrue(speeds.vxMetersPerSecond > 0.625);
            else if (offset == 0.065) assertEquals(0.625, speeds.vxMetersPerSecond, 1e-9);
            else assertEquals(0.25, speeds.vxMetersPerSecond, 1e-9);
        }
    }

    @Test
    void poseOnlyConvergesFromMovingStartAcrossAngleWrap() {
        var controller = new PosePrecisionController(null);
        var goal = new Pose2d(2, 3, Rotation2d.fromDegrees(-175));
        var pose = new Pose2d(2.4, 2.8, Rotation2d.fromDegrees(175));
        var speeds = new ChassisSpeeds(0.7, -0.3, 0.1);
        controller.reset(goal, pose, speeds, false, 0);
        for (int i = 1; i <= 200 && !controller.settled(); i++) {
            speeds = controller.calculate(pose, speeds, i * 20_000L);
            if (i == 1) {
                assertTrue(speeds.vxMetersPerSecond > 0.55);
                assertTrue(speeds.vyMetersPerSecond < -0.15);
                assertTrue(speeds.omegaRadiansPerSecond > 0);
            }
            pose = pose.exp(speeds.toTwist2d(0.02));
        }
        assertTrue(controller.settled());
        assertFalse(controller.usingLaser());
        assertEquals(0, pose.getTranslation().getDistance(goal.getTranslation()), 0.0254);
        assertEquals(0, pose.relativeTo(goal).getRotation().getDegrees(), 1);
    }
}
