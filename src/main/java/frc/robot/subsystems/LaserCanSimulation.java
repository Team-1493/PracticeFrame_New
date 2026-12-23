package frc.robot.subsystems;

import java.util.ArrayDeque;
import java.util.Random;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** A forward ray hitting a two-meter-wide wall centered on an AprilTag. */
public final class LaserCanSimulation {
    private static final String PREFIX = "LaserCAN/Sim/";
    private static final double HALF_WIDTH = 1.0;
    private final Pose2d tag;
    private final Transform2d mount;
    private final Random random = new Random(1493);
    private record Sample(double readyAt, double meters) {}
    private final ArrayDeque<Sample> pending = new ArrayDeque<>();
    private double nextSample;
    private Sample delivered;

    public LaserCanSimulation(Pose2d tag, Transform2d mount) {
        this.tag = tag;
        this.mount = mount;
        SmartDashboard.setDefaultBoolean(PREFIX + "Disconnected", false);
        SmartDashboard.setDefaultNumber(PREFIX + "WallOffsetMeters", 0);
        SmartDashboard.setDefaultNumber(PREFIX + "NoiseMm", 2);
        SmartDashboard.setDefaultNumber(PREFIX + "PeriodMs", 33);
        SmartDashboard.setDefaultNumber(PREFIX + "LatencyMs", 33);
        SmartDashboard.setDefaultNumber(PREFIX + "MaxRangeMeters", 1.3);
        SmartDashboard.setDefaultNumber(PREFIX + "DropoutPercent", 0);
    }

    /** Positive offset moves the wall out along the tag normal, toward the robot. */
    double rayDistance(Pose2d truth, double offset) {
        Pose2d beam = truth.transformBy(mount).relativeTo(tag);
        double dx = beam.getRotation().getCos();
        if (dx >= -1e-9 || beam.getX() <= offset) return Double.NaN;
        double distance = (offset - beam.getX()) / dx;
        double hitY = beam.getY() + distance * beam.getRotation().getSin();
        return Math.abs(hitY) <= HALF_WIDTH ? distance : Double.NaN;
    }

    /** Capture from ground truth, then hold the latest delivered frame between updates. */
    public double sample(Pose2d truth, double now) {
        double distance = rayDistance(truth, setting("WallOffsetMeters", 0));
        SmartDashboard.putNumber(PREFIX + "TrueGapMeters", distance);
        if (SmartDashboard.getBoolean(PREFIX + "Disconnected", false)) {
            reset();
            return Double.NaN;
        }
        if (now >= nextSample) {
            double period = Math.max(1, setting("PeriodMs", 33)) / 1000;
            double latency = MathUtil.clamp(setting("LatencyMs", 33), 0, 1000) / 1000;
            // Keep the nominal sample cadence on a 20 ms scheduler, skipping missed frames.
            if (nextSample == 0 || now - nextSample >= period) nextSample = now;
            nextSample += period;

            double measured = Double.NaN;
            if (distance <= setting("MaxRangeMeters", 1.3)
                    && random.nextDouble() * 100 >= setting("DropoutPercent", 0)) {
                double noise = Math.max(0, setting("NoiseMm", 2)) / 1000;
                measured = distance + (2 * random.nextDouble() - 1) * noise;
            }
            pending.addLast(new Sample(now + latency, measured));
        }
        while (!pending.isEmpty() && pending.getFirst().readyAt() <= now) {
            delivered = pending.removeFirst();
        }
        // The hardware freshness check uses CAN arrival time, after sensor latency.
        if (delivered == null || now - delivered.readyAt() > LaserCanFrameMonitor.MAX_AGE_MS / 1000.0) {
            return Double.NaN;
        }
        return delivered.meters();
    }

    /** Discard in-flight frames after teleporting the robot or disconnecting the sensor. */
    public void reset() {
        pending.clear();
        nextSample = 0;
        delivered = null;
    }

    private static double setting(String key, double fallback) {
        double value = SmartDashboard.getNumber(PREFIX + key, fallback);
        return Double.isFinite(value) ? value : fallback;
    }
}
