package frc.robot.subsystems;

import static frc.robot.constants.HeadingControllerConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

/** Selects the teleop angular rate. All headings are in the field coordinate frame. */
final class TeleopHeadingController {
    enum State { MANUAL, COASTING, SNAPPING, HOLDING, IDLE }

    private final ProfiledPIDController controller = new ProfiledPIDController(
            HEADINGCONTROLLER_KP, 0, HEADINGCONTROLLER_KD,
            new TrapezoidProfile.Constraints(HEADINGCONTROLLER_VMAX, MAX_ALPHA_RAD_PER_SEC_SQ));

    private State state = State.IDLE;
    private Rotation2d target = Rotation2d.kZero;
    private double coastUntil;
    private double snapUntil;

    TeleopHeadingController() {
        controller.enableContinuousInput(-Math.PI, Math.PI);
    }

    void reset(Rotation2d heading, double measuredOmega) {
        state = State.IDLE;
        target = heading;
        coastUntil = 0;
        snapUntil = 0;
        controller.reset(heading.getRadians(), measuredOmega);
    }

    void snapTo(Rotation2d heading, double now) {
        target = heading;
        snapUntil = now + SNAP_SECONDS;
        coastUntil = 0;
    }

    /** Called once per drive cycle with deadbanded inputs and FPGA time in seconds. */
    double calculate(double now, Rotation2d heading, double measuredOmega,
                     double manualOmega, boolean translating) {
        // Manual input wins even when a POV press occurred in this same scheduler cycle.
        if (manualOmega != 0) {
            state = State.MANUAL;
            snapUntil = 0;
            coastUntil = 0;
            target = heading;
            return manualOmega;
        }

        boolean snapping = snapRemaining(now) > 0;
        if (state == State.MANUAL && !snapping) {
            coastUntil = now + COAST_SECONDS;
        }
        if (coastRemaining(now) > 0) {
            state = State.COASTING;
            target = heading;
            return 0;
        }
        if (!snapping && !translating) {
            // Keep the target through a bump while stationary.
            state = State.IDLE;
            return 0;
        }

        if (state != State.HOLDING && state != State.SNAPPING) {
            controller.reset(heading.getRadians(), measuredOmega);
        }
        state = snapping ? State.SNAPPING : State.HOLDING;
        double correction = controller.calculate(heading.getRadians(), target.getRadians());
        // Phoenix takes a velocity request, so track the profile velocity plus position feedback.
        double omega = controller.getSetpoint().velocity + correction;
        return MathUtil.clamp(omega, -HEADINGCONTROLLER_VMAX, HEADINGCONTROLLER_VMAX);
    }

    double coastRemaining(double now) {
        return Math.max(0, coastUntil - now);
    }

    double snapRemaining(double now) {
        return Math.max(0, snapUntil - now);
    }

    State getState() {
        return state;
    }

    Rotation2d getTarget() {
        return target;
    }

    void applyConstants() {
        controller.setPID(
            HEADINGCONTROLLER_KP,
            0,
            HEADINGCONTROLLER_KD
        );

        controller.setConstraints(
            new TrapezoidProfile.Constraints(
                HEADINGCONTROLLER_VMAX,
                MAX_ALPHA_RAD_PER_SEC_SQ
            )
        );
    }

}
