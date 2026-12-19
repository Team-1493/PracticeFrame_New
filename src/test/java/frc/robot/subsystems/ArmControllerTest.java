package frc.robot.subsystems;

import static frc.robot.subsystems.ArmController.Mode.*;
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
        for (var in : new Inputs[] { clear(-45), new Inputs(-43, -43, 0, true, false, true),
                new Inputs(-45, -45, -12, true, false, true), new Inputs(-45, -43, 0, true, false, true) }) {
            controller.start();
            assertEquals(DROPPING, controller.update(in, true, true, 0));
            assertEquals(FAULT, controller.update(in, true, true, 1.1));
        }
    }

    @Test
    void invalidFeedbackAndContradictorySwitchesBlockMotion() {
        for (var in : new Inputs[] { new Inputs(5, 5, 0, false, false, false),
                new Inputs(0, 5, 0, false, false, true), clear(Double.NaN), clear(92),
                new Inputs(0, 0, 0, true, false, true), new Inputs(0, 0, 0, false, true, true),
                new Inputs(-45, -45, 0, true, true, true) }) {
            controller.start();
            assertEquals(FAULT, controller.update(in, false, false, 0));
        }
    }
}
