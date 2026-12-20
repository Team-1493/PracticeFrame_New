package frc.robot.subsystems;

import static frc.robot.subsystems.ArmController.Mode.*;
import static frc.robot.subsystems.ArmController.ZeroStatus.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import frc.robot.subsystems.ArmController.Inputs;

class ArmControllerTest {
    private final ArmController controller = new ArmController();
    private final Inputs seated = new Inputs(-45, -45, 0, true, false, true);

    private static Inputs clear(double degrees) {
        return new Inputs(degrees, degrees, 0, false, false, true);
    }

    @BeforeEach
    void start() {
        controller.start();
    }

    @Test
    void bottomCoastsBeforeItCanPressAndReleaseReturnsToRest() {
        assertEquals(POSITION, controller.update(clear(60), true, true, 0));
        assertEquals(DROPPING, controller.update(clear(-40), true, true, 1));
        assertEquals(DROPPING, controller.update(clear(-44), true, true, 1.1));
        assertEquals(DROPPING, controller.update(seated, true, true, 1.2));
        assertEquals(RESTING, controller.update(seated, true, false, 1.31));
        assertEquals(PRESSING, controller.update(seated, true, true, 1.4));
        assertEquals(RESTING, controller.update(seated, true, false, 1.42));
    }

    @Test
    void startingBelowApproachDoesNotCommandAnUpwardMoveUntilAnotherPreset() {
        assertEquals(DROPPING, controller.update(seated, true, false, 0));
        assertEquals(RESTING, controller.update(seated, true, false, 0.2));
        controller.stop();
        assertEquals(IDLE, controller.update(seated, true, true, 0.3));
        controller.start();
        assertEquals(POSITION, controller.update(seated, false, true, 0.4));
    }

    @Test
    void lostContactStopsPressureAndLatchesFault() {
        controller.update(seated, true, true, 0);
        assertEquals(PRESSING, controller.update(seated, true, true, 0.2));
        assertEquals(FAULT, controller.update(clear(-45), true, true, 0.22));
        assertEquals(FAULT, controller.update(seated, true, true, 0.5));
    }

    @Test
    void unconfirmedBottomNeverPresses() {
        for (var in : new Inputs[] { clear(-41), new Inputs(-43, -45, 0, true, false, true),
                new Inputs(-45, -45, -12, true, false, true) }) {
            controller.start();
            controller.checkBottom(in, 0);
            assertEquals(DROPPING, controller.update(in, true, true, 0));
            controller.checkBottom(in, 1.1);
            assertEquals(FAULT, controller.update(in, true, true, 1.1));
        }
    }

    @Test
    void invalidFeedbackAndContradictorySwitchesBlockMotion() {
        for (var in : new Inputs[] { new Inputs(5, 5, 0, false, false, false),
                new Inputs(0, Double.NaN, 0, false, false, true), clear(Double.NaN), clear(92),
                new Inputs(0, 0, 0, true, false, true), new Inputs(0, 0, 0, false, true, true),
                new Inputs(-45, -45, 0, true, true, true) }) {
            controller.start();
            assertEquals(FAULT, controller.update(in, false, false, 0));
        }
    }

    @Test
    void disagreementIsDiagnosticOnlyEvenIfItPersists() {
        var moving = new Inputs(6.5, 10.81, 212, false, false, true);
        assertEquals(4.31, moving.disagreementDegrees(), 1e-6);
        for (int i = 0; i < 25; i++) {
            controller.checkBottom(moving, i * 0.02);
            assertEquals(POSITION, controller.update(moving, false, false, i * 0.02));
        }
        assertEquals(PENDING, controller.zeroStatus());
    }

    @Test
    void passiveCheckWaitsForHealthyStableContactAndRetainsLastReading() {
        controller.stop();
        controller.checkBottom(clear(30), 0);
        controller.checkBottom(clear(30), 1);
        assertEquals(PENDING, controller.zeroStatus());
        controller.checkBottom(seated, 2);
        controller.checkBottom(new Inputs(-45, -45, 0, true, false, false), 2.08);
        controller.checkBottom(seated, 2.1);
        controller.checkBottom(new Inputs(-45, -45, -12, true, false, true), 2.18);
        var contact = new Inputs(-45, -44.5, 0, true, false, true);
        controller.checkBottom(contact, 2.2);
        controller.checkBottom(contact, 2.28);
        assertEquals(PENDING, controller.zeroStatus());
        controller.checkBottom(contact, 2.31);
        assertEquals(VERIFIED, controller.zeroStatus());
        assertEquals(IDLE, controller.mode());
        controller.checkBottom(clear(60), 3);
        assertEquals(-44.5, controller.lastBottomAngle());
        assertEquals(0.5, controller.zeroErrorDegrees());
    }

    @Test
    void eachReturnRechecksCalibrationAndWarningBlocksPressure() {
        var edge = new Inputs(-44, -44, 0, true, false, true);
        controller.checkBottom(edge, 0);
        controller.checkBottom(edge, 0.11);
        assertEquals(VERIFIED, controller.zeroStatus());
        controller.checkBottom(clear(0), 1);
        var warning = new Inputs(-43, -43, 0, true, false, true);
        controller.checkBottom(warning, 2);
        controller.update(warning, true, true, 2);
        controller.checkBottom(warning, 2.11);
        assertEquals(WARNING, controller.zeroStatus());
        assertEquals(RESTING, controller.update(warning, true, true, 2.11));
        assertEquals(RESTING, controller.update(warning, true, true, 3.2));
        controller.start();
        assertEquals(POSITION, controller.update(warning, false, false, 3.3));
    }

    @Test
    void matchingEncodersCanStillFailCalibrationAndReselectingCannotBypassIt() {
        var shifted = new Inputs(-42, -42, 0, true, false, true);
        controller.stop();
        controller.checkBottom(shifted, 0);
        controller.checkBottom(shifted, 0.11);
        assertEquals(OFFSET_FAULT, controller.zeroStatus());
        controller.start();
        assertEquals(FAULT, controller.update(shifted, false, false, 0.12));
        controller.checkBottom(clear(0), 1);
        controller.start();
        assertEquals(FAULT, controller.update(clear(0), false, false, 1));
        controller.checkBottom(seated, 2);
        controller.checkBottom(seated, 2.11);
        assertEquals(VERIFIED, controller.zeroStatus());
        assertEquals(FAULT, controller.mode());
        controller.start();
        assertEquals(POSITION, controller.update(seated, false, false, 2.2));
    }

    @Test
    void startupSwitchConflictCannotVerifyAndBriefRecoveryCannotClearFault() {
        var both = new Inputs(-45, -45, 0, true, true, true);
        controller.stop();
        controller.checkBottom(both, 0);
        controller.checkBottom(both, 0.11);
        assertEquals(SWITCH_FAULT, controller.zeroStatus());
        controller.checkBottom(seated, 0.12);
        controller.checkBottom(seated, 0.19);
        assertEquals(SWITCH_FAULT, controller.zeroStatus());
        controller.checkBottom(seated, 0.23);
        assertEquals(VERIFIED, controller.zeroStatus());
    }

    @Test
    void missingSwitchAtBottomRequiresStableEvidence() {
        controller.checkBottom(clear(-45), 0);
        controller.checkBottom(seated, 0.08);
        controller.checkBottom(clear(-45), 0.15);
        assertEquals(PENDING, controller.zeroStatus());
        controller.checkBottom(clear(-45), 0.26);
        assertEquals(SWITCH_FAULT, controller.zeroStatus());
        assertEquals(FAULT, controller.update(clear(-45), false, false, 0.27));
    }
}
