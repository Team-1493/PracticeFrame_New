package frc.robot.subsystems;

import static frc.robot.constants.ArmConstants.*;

/** One preset at a time. A fault requires a fresh preset request. */
final class ArmController {
    enum Mode { IDLE, POSITION, DROPPING, RESTING, PRESSING, FAULT }
    enum ZeroStatus { PENDING, VERIFIED, WARNING, OFFSET_FAULT, SWITCH_FAULT }

    record Inputs(double degrees, double absoluteDegrees, double degreesPerSecond,
                  boolean bottom, boolean top, boolean healthy) {
        boolean valid() {
            return healthy && Double.isFinite(degrees) && Double.isFinite(absoluteDegrees)
                    && Double.isFinite(degreesPerSecond);
        }

        double disagreementDegrees() {
            return Math.abs(degrees - absoluteDegrees);
        }

        boolean stationary() {
            return Math.abs(degreesPerSecond) < SETTLED_SPEED_DEG_PER_SEC;
        }
    }

    private Mode mode = Mode.IDLE;
    private double dropStart;
    private double contactStart;
    private String fault = "";
    private ZeroStatus zeroStatus = ZeroStatus.PENDING;
    private double lastBottomAngle = Double.NaN;
    private double checkStart = Double.NaN;
    private ZeroStatus candidate = ZeroStatus.PENDING;

    // Runs during disabled, idle and commanded operation. Only a stable physical reference
    // can establish calibration or clear a failed check. Never change the encoder offset.
    void checkBottom(Inputs in, double now) {
        ZeroStatus sample = classifyBottom(in);
        if (sample != candidate) {
            candidate = sample;
            checkStart = now;
        }
        if (candidate == ZeroStatus.PENDING || now - checkStart < SETTLE_SECONDS) return;
        zeroStatus = candidate;
        if (zeroStatus != ZeroStatus.SWITCH_FAULT) lastBottomAngle = in.absoluteDegrees();
    }

    private static ZeroStatus classifyBottom(Inputs in) {
        if (!in.valid() || !in.stationary()) return ZeroStatus.PENDING;
        if (!in.bottom()) {
            return in.absoluteDegrees() <= BOTTOM_SWITCH_EXPECTED_DEGREES
                    ? ZeroStatus.SWITCH_FAULT : ZeroStatus.PENDING;
        }
        if (in.top()) return ZeroStatus.SWITCH_FAULT;
        double error = Math.abs(in.absoluteDegrees() - BOTTOM_STOP);
        if (error > ZERO_FAULT_DEGREES) return ZeroStatus.OFFSET_FAULT;
        return error > TOLERANCE ? ZeroStatus.WARNING : ZeroStatus.VERIFIED;
    }

    ZeroStatus zeroStatus() { return zeroStatus; }
    double lastBottomAngle() { return lastBottomAngle; }
    double zeroErrorDegrees() { return lastBottomAngle - BOTTOM_STOP; }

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
        if (zeroStatus == ZeroStatus.OFFSET_FAULT) return fail("CANcoder outside bottom calibration tolerance");
        if (zeroStatus == ZeroStatus.SWITCH_FAULT) return fail("Check bottom switch and arm position");
        if (!in.valid() || in.degrees() < BOTTOM_STOP - TOLERANCE || in.degrees() > TOP_STOP + TOLERANCE) {
            return fail("Invalid arm feedback or travel outside limits");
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

        double fusedError = Math.abs(in.degrees() - BOTTOM_STOP);
        double absoluteError = Math.abs(in.absoluteDegrees() - BOTTOM_STOP);
        boolean seated = in.bottom() && in.stationary()
                && fusedError <= TOLERANCE && absoluteError <= TOLERANCE;
        // A settled calibration warning permits unpowered rest, never a pressure override.
        if (zeroStatus == ZeroStatus.WARNING && candidate == ZeroStatus.WARNING && in.bottom() && in.stationary()
                && fusedError <= ZERO_FAULT_DEGREES && absoluteError <= ZERO_FAULT_DEGREES) {
            contactStart = Double.NaN;
            return mode = Mode.RESTING;
        }
        if (!seated) {
            contactStart = Double.NaN;
            if (mode != Mode.DROPPING) return fail("Lost bottom contact");
        } else {
            if (Double.isNaN(contactStart)) contactStart = now;
            if (now - contactStart >= SETTLE_SECONDS) return mode = press ? Mode.PRESSING : Mode.RESTING;
        }
        if (now - dropStart > 1.0) return fail("Bottom contact timed out");
        return mode;
    }

    Mode mode() { return mode; }
    String fault() { return fault; }
}
