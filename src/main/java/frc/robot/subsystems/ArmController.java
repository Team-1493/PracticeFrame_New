package frc.robot.subsystems;

import static frc.robot.ArmConstants.*;

/** One preset at a time. A fault requires a fresh preset request. */
final class ArmController {
    enum Mode { IDLE, POSITION, DROPPING, RESTING, PRESSING, FAULT }

    record Inputs(double degrees, double absoluteDegrees, double degreesPerSecond,
                  boolean bottom, boolean top, boolean healthy) {}

    private Mode mode = Mode.IDLE;
    private double dropStart;
    private double contactStart;
    private String fault = "";

    void start() {
        mode = Mode.POSITION;
        fault = "";
        contactStart = Double.NaN;
    }

    void stop() {
        if (mode != Mode.FAULT) mode = Mode.IDLE;
    }

    Mode fail(String reason) {
        fault = reason;
        return mode = Mode.FAULT;
    }

    Mode update(Inputs in, boolean bottomPreset, boolean press, double now) {
        if (mode == Mode.FAULT || mode == Mode.IDLE) return mode;
        if (!in.healthy() || !Double.isFinite(in.degrees()) || !Double.isFinite(in.absoluteDegrees())
                || !Double.isFinite(in.degreesPerSecond())
                || Math.abs(in.degrees() - in.absoluteDegrees()) > 3.0
                || in.degrees() < BOTTOM_STOP - TOLERANCE || in.degrees() > TOP_STOP + TOLERANCE) {
            return fail("Invalid or inconsistent arm feedback");
        }
        if ((in.bottom() && in.top()) || (in.bottom() && in.degrees() > APPROACH)
                || (in.top() && in.degrees() < TOP_TARGET)) {
            return fail("Limit switch disagrees with position");
        }
        if (!bottomPreset) return mode;

        // If already below the approach point, never lift the arm to drop it again.
        if (mode == Mode.POSITION) {
            if (in.degrees() > APPROACH + 0.5) return mode;
            mode = Mode.DROPPING;
            dropStart = now;
        }

        boolean seated = in.bottom() && Math.abs(in.degrees() - BOTTOM_STOP) <= TOLERANCE
                && Math.abs(in.absoluteDegrees() - BOTTOM_STOP) <= TOLERANCE
                && Math.abs(in.degreesPerSecond()) < 3.0;
        if (!seated) {
            contactStart = Double.NaN;
            if (mode != Mode.DROPPING) return fail("Lost bottom contact");
        } else {
            if (Double.isNaN(contactStart)) contactStart = now;
            if (now - contactStart >= 0.10) return mode = press ? Mode.PRESSING : Mode.RESTING;
        }
        if (now - dropStart > 1.0) return fail("Bottom contact timed out");
        return mode;
    }

    Mode mode() { return mode; }
    String fault() { return fault; }
}
