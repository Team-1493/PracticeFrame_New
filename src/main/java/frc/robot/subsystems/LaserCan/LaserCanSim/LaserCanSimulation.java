package frc.robot.subsystems.LaserCan.LaserCanSim;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Random;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.LaserCan.LaserCanFrameMonitor;

/** A single LaserCAN beam measuring the nearest wall in front of the sensor. */
public final class LaserCanSimulation {
    private static final String PREFIX = "LaserCAN/Sim/";
    private double wallOffset;
    private List<Wall> walls = FieldWalls.create(0);
    private final Transform2d mount;
    private final Random random = new Random(1493);
    private record Sample(double readyAt, double meters) {}
    private final ArrayDeque<Sample> pending = new ArrayDeque<>();
    private double nextSample;
    private Sample delivered;
    private boolean fresh;

    public LaserCanSimulation(Transform2d mount) {
        this.mount = mount;
        SmartDashboard.setDefaultBoolean(PREFIX + "Disconnected", false);
        SmartDashboard.setDefaultNumber(PREFIX + "WallOffsetMeters", 0);
        SmartDashboard.setDefaultNumber(PREFIX + "NoiseMm", 2);
        SmartDashboard.setDefaultNumber(PREFIX + "PeriodMs", 33);
        SmartDashboard.setDefaultNumber(PREFIX + "LatencyMs", 33);
        SmartDashboard.setDefaultNumber(PREFIX + "MaxRangeMeters", 1.3);
        SmartDashboard.setDefaultNumber(PREFIX + "DropoutPercent", 0);
    }

    /** Read the simulated sensor at the robot's field pose. Returns NaN until a valid sample arrives. */
    public double getDistanceMeters(Pose2d robotPose) {
        return sample(robotPose, Timer.getFPGATimestamp());
    }

    /** True beam distance before applying the sensor's range limit and noise. */
    public double rayDistance(Pose2d truth, double offset) {
        if (offset != wallOffset) {
            wallOffset = offset;
            walls = FieldWalls.create(offset);
        }

        Pose2d sensor = truth.transformBy(mount);
        double closest = Double.POSITIVE_INFINITY;
        for (Wall wall : walls) {
            double distance = wall.distanceFrom(sensor);
            if (distance < closest) closest = distance; // NaN misses are ignored.
        }
        return Double.isFinite(closest) ? closest : Double.NaN;
    }

    /** Capture from ground truth, then hold the latest delivered frame between updates. */
    public double sample(Pose2d truth, double now) {
        double distance = rayDistance(truth, setting("WallOffsetMeters", 0));
        SmartDashboard.putNumber(PREFIX + "TrueGapMeters", distance);
        if (SmartDashboard.getBoolean(PREFIX + "Disconnected", false)) {
            // Stop delivery but let the last received frame age out just like hardware.
            pending.clear();
            nextSample = 0;
        } else if (now >= nextSample) {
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
        fresh = delivered != null && now <= delivered.readyAt() + LaserCanFrameMonitor.MAX_AGE_MS / 1000.0;
        return fresh ? delivered.meters() : Double.NaN;
    }

    public boolean hasFreshFrame() {
        return fresh;
    }

    /** Discard in-flight frames after teleporting the robot. */
    public void reset() {
        pending.clear();
        nextSample = 0;
        delivered = null;
        fresh = false;
    }

    private static double setting(String key, double fallback) {
        double value = SmartDashboard.getNumber(PREFIX + key, fallback);
        return Double.isFinite(value) ? value : fallback;
    }
}
