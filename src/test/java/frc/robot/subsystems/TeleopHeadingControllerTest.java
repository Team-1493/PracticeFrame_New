package frc.robot.subsystems;

import static edu.wpi.first.math.geometry.Rotation2d.*;
import static frc.robot.constants.HeadingControllerConstants.COAST_SECONDS;
import static frc.robot.subsystems.TeleopHeadingController.State.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Rotation2d;

class TeleopHeadingControllerTest {
    private final TeleopHeadingController control = new TeleopHeadingController();

    @Test
    void idleBumpPreservesSnapTargetUntilTranslationResumes() {
        control.snapTo(kCCW_90deg, 1);
        assertTrue(control.calculate(1, kZero, 0, 0, false) > 0);
        assertEquals(SNAPPING, control.getState());
        assertEquals(0, control.calculate(3, kCCW_90deg, 0, 0, false));
        var bumped = fromDegrees(110);
        assertEquals(0, control.calculate(4, bumped, 0, 0, false));
        assertEquals(IDLE, control.getState());
        assertEquals(kCCW_90deg, control.getTarget());
        assertTrue(control.calculate(5, bumped, 0, 0, true) < 0);
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void manualRotationCancelsSnapAndTracksInertiaUntilCoastEnds() {
        control.snapTo(kCCW_90deg, 0);
        control.calculate(0, kZero, 0, 0, true);
        assertEquals(-2, control.calculate(0.5, fromDegrees(30), 1, -2, true));
        assertEquals(MANUAL, control.getState());
        assertEquals(fromDegrees(30), control.getTarget());
        double releaseTime = 1.0;
        double coastEnd = releaseTime + COAST_SECONDS;
        assertEquals(0, control.calculate(releaseTime, fromDegrees(20), -1, 0, true));
        assertEquals(COASTING, control.getState());
        assertEquals(0, control.calculate(coastEnd - 0.01, fromDegrees(15), 0, 0, false));
        assertEquals(COASTING, control.getState());
        assertEquals(fromDegrees(15), control.getTarget());
        assertTrue(control.calculate(coastEnd, fromDegrees(14), 0, 0, true) > 0);
        assertEquals(HOLDING, control.getState());
    }

    @Test
    void simultaneousManualInputWinsAndFreshSnapOverridesCoasting() {
        control.snapTo(k180deg, 0);
        assertEquals(1, control.calculate(0, kZero, 0, 1, false));
        assertEquals(kZero, control.getTarget());
        control.calculate(0.5, kZero, 0, 0, false);
        assertEquals(COASTING, control.getState());
        control.snapTo(kCW_90deg, 1);
        assertTrue(control.calculate(1, kZero, 0, 0, true) < 0);
        assertEquals(SNAPPING, control.getState());
        control.snapTo(kCCW_90deg, 2);
        control.calculate(3.99, kZero, 0, 0, false);
        assertEquals(SNAPPING, control.getState());
        control.calculate(4, kZero, 0, 0, true);
        assertEquals(HOLDING, control.getState());
        assertEquals(kCCW_90deg, control.getTarget());
    }

    @Test
    void snapOnReleaseStartsImmediatelyAndContinuesWhenTranslationStarts() {
        control.calculate(0, kZero, 0, 1, false);
        control.snapTo(kCCW_90deg, 1);
        control.calculate(1, kZero, 0, 0, false);
        assertEquals(SNAPPING, control.getState());
        assertEquals(0, control.coastRemaining(1));
        assertEquals(2, control.snapRemaining(1));
        assertTrue(control.calculate(1.02, kZero, 0, 0, true) > 0);
        assertEquals(SNAPPING, control.getState());
        assertEquals(kCCW_90deg, control.getTarget());
    }

    @Test
    void reenableClearsSnapAndCoastAndSeedsCurrentHeading() {
        control.snapTo(kCCW_90deg, 0);
        control.calculate(0, kZero, 0, 0, false);
        var current = fromDegrees(110);
        control.reset(current, 0);
        assertEquals(0, control.calculate(0.5, current, 0, 0, false));
        assertEquals(IDLE, control.getState());
        assertEquals(current, control.getTarget());

        control.calculate(1, current, 0, 1, true);
        control.calculate(1.1, current, 0, 0, true);
        control.reset(kZero, 0);
        assertEquals(0, control.calculate(1.2, kZero, 0, 0, true));
        assertEquals(HOLDING, control.getState());
        assertEquals(kZero, control.getTarget());
    }

    @Test
    void smallCorrectionTakesShortestPathAcrossWrap() {
        control.snapTo(fromDegrees(-179), 0);
        double omega = control.calculate(0, fromDegrees(179), 0, 0, false);
        assertTrue(omega > 0 && omega < 0.47);
    }

    @Test
    void halfTurnFitsInsideSnapWindowWithIdealVelocityTracking() {
        control.snapTo(k180deg, 0);
        Rotation2d angle = kZero;
        double omega = 0;
        for (int i = 0; i < 100; i++) {
            omega = control.calculate(i * 0.02, angle, omega, 0, false);
            assertTrue(Math.abs(omega) <= 4.0);
            angle = angle.plus(fromRadians(omega * 0.02));
        }
        assertEquals(0, k180deg.minus(angle).getDegrees(), 1.0);
        assertEquals(0, omega, 0.1);
    }
}
