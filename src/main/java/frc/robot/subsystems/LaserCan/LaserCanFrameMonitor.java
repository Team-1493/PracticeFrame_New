package frc.robot.subsystems.LaserCan;

import edu.wpi.first.hal.CANAPIJNI;
import edu.wpi.first.hal.CANStreamMessage;
import edu.wpi.first.hal.can.CANJNI;
import edu.wpi.first.hal.can.CANStreamOverflowException;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Watch measurement arrivals independently of Grapple's 500 ms measurement cache.
 * A stream does not consume frames from the vendor driver's receive queue.
 */
public final class LaserCanFrameMonitor implements AutoCloseable {
    // grapple-frc-msgs 2025.0.11 (libgrapplefrc 2026.0.0): distance sensor 6,
    // manufacturer 6, measurement API class 0. Ignore the four API index bits.
    private static final int MEASUREMENT_ID = (6 << 24) | (6 << 16);
    private static final int MASK = 0x1fff_fc3f;
    public static final int MAX_AGE_MS = 100; // three 33 ms ranging periods
    private final CANStreamMessage[] frames = new CANStreamMessage[16];
    private int handle;
    private long lastFrame = -1;

    LaserCanFrameMonitor(int canId) {
        try {
            handle = CANJNI.openCANStreamSession(MEASUREMENT_ID | canId, MASK, frames.length);
        } catch (RuntimeException e) {
            DriverStation.reportWarning("LaserCAN freshness unavailable: " + e.getMessage(), false);
        }
    }

    boolean isFresh() {
        if (handle == 0) return false;
        try {
            int count = CANJNI.readCANStreamSession(handle, frames, frames.length);
            if (count > 0) lastFrame = frames[count - 1].timestamp;
            return isRecent(lastFrame, CANAPIJNI.getCANPacketBaseTime());
        } catch (CANStreamOverflowException | RuntimeException e) {
            lastFrame = -1;
            return false;
        }
    }

    public static boolean isRecent(long timestamp, long now) {
        // The CAN clock wraps every 2^32 milliseconds.
        return timestamp >= 0 && ((now - timestamp) & 0xffff_ffffL) <= MAX_AGE_MS;
    }

    @Override
    public void close() {
        if (handle != 0) {
            CANJNI.closeCANStreamSession(handle);
            handle = 0;
        }
    }
}
