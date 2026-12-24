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
        var tangent = end.anchor().minus(end.prevControl());
        assertEquals(90, tangent.getAngle().getDegrees(), 1e-6);
        var error = tagGoal.getTranslation().minus(new Pose2d(3.995, 1.91, Rotation2d.kZero).getTranslation());
        var direction = DriveToPose.tagDirection(error, tagGoal);
        assertEquals(90, direction.getAngle().getDegrees(), 1e-6);
    }
}
