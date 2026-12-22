package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class DriveToTagTest {
    @Test
    void offsetFollowsTheTagNormalAndFacesTheTag() {
        var goal = DriveToTag.goalForTag(20, 1.0).orElseThrow();
        assertEquals(3.0, goal.getX(), 1e-9);
        assertEquals(4.0, goal.getY(), 1e-9);
        assertEquals(0.0, goal.getRotation().getRadians(), 1e-9);

        var second = DriveToTag.goalForTag(19, 1.5).orElseThrow();
        assertEquals(2.5, second.getX(), 1e-9);
        assertEquals(4.3556, second.getY(), 1e-9);
    }

    @Test
    void missingTagOrInvalidDistanceHasNoGoal() {
        assertTrue(DriveToTag.goalForTag(-1, 1).isEmpty());
        assertTrue(DriveToTag.goalForTag(999, 1).isEmpty());
        assertTrue(DriveToTag.goalForTag(20, -1).isEmpty());
        assertTrue(DriveToTag.goalForTag(20, Double.NaN).isEmpty());
    }
}
