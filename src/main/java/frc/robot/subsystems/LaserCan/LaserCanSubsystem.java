package frc.robot.subsystems.LaserCan;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import au.grapplerobotics.ConfigurationFailedException;
import au.grapplerobotics.LaserCan;
import au.grapplerobotics.interfaces.LaserCanInterface;
import au.grapplerobotics.simulation.MockLaserCan;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** Short-range distance from the LaserCAN sensor face to the target. */
public class LaserCanSubsystem extends SubsystemBase implements AutoCloseable {
    private static final int CAN_ID = 1;

    private final LaserCanInterface sensor;
    private final LaserCanFrameMonitor frameMonitor;
    private DoubleSupplier simulatedDistance;
    private BooleanSupplier simulatedFresh = () -> true;
    private boolean fresh;
    private double distanceMeters = Double.NaN;

    public LaserCanSubsystem() {
        this(RobotBase.isReal() ? new LaserCan(CAN_ID) : new MockLaserCan());
    }

    public LaserCanSubsystem(LaserCanInterface sensor) {
        this.sensor = sensor;
        frameMonitor = RobotBase.isReal() ? new LaserCanFrameMonitor(CAN_ID) : null;
        try {
            sensor.setRangingMode(LaserCan.RangingMode.SHORT);
            // Center the full 16 x 16 field of view at (8, 8).
            sensor.setRegionOfInterest(new LaserCan.RegionOfInterest(8, 8, 16, 16));
            sensor.setTimingBudget(LaserCan.TimingBudget.TIMING_BUDGET_33MS);
        } catch (ConfigurationFailedException e) {
            DriverStation.reportWarning("LaserCAN " + CAN_ID + " configuration failed: " + e.getMessage(), false);
        }
    }

    /** Supply a simulated distance in meters, or NaN for a missing return. */
    public void setSimDistanceSupplier(DoubleSupplier supplier) {
        setSimDistanceSupplier(supplier, () -> true);
    }

    public void setSimDistanceSupplier(DoubleSupplier supplier, BooleanSupplier freshFrame) {
        simulatedDistance = supplier;
        simulatedFresh = freshFrame;
    }

    @Override
    public void periodic() {
        if (sensor instanceof MockLaserCan mock && simulatedDistance != null) {
            updateMockMeasurement(mock);
        }
        fresh = frameMonitor == null ? simulatedFresh.getAsBoolean() : frameMonitor.isFresh();
        var measurement = sensor.getMeasurement();
        if (measurement != null && measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT
                && !measurement.is_long && measurement.distance_mm > 0) {
            distanceMeters = measurement.distance_mm / 1000.0;
        } else {
            distanceMeters = Double.NaN;
        }

        SmartDashboard.putBoolean("LaserCAN/Fresh", hasFreshMeasurement());
        SmartDashboard.putBoolean("LaserCAN/Valid", hasValidMeasurement());
        SmartDashboard.putNumber("LaserCAN/DistanceMeters", distanceMeters);
    }

    private void updateMockMeasurement(MockLaserCan mock) {
        long mm = Math.round(simulatedDistance.getAsDouble() * 1000);
        if (mm > 0 && mm <= Integer.MAX_VALUE) {
            mock.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT, (int) mm, 0);
        } else {
            mock.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_OUT_OF_BOUNDS, 0, 0);
        }
    }

    /**
     * Returns the latest short-range distance in meters, or NaN if unavailable.
     * The Grapple driver can repeat the last frame for up to 500 ms after CAN loss.
     */
    public double getDistanceMeters() {
        return distanceMeters;
    }

    /** Use for motion control. Mock measurements are supplied directly by the simulator. */
    public double getFreshDistanceMeters() {
        return fresh ? distanceMeters : Double.NaN;
    }

    @Override
    public void close() {
        if (frameMonitor != null) frameMonitor.close();
    }

    public boolean hasValidMeasurement() {
        return Double.isFinite(distanceMeters);
    }

    /** True for a recent CAN frame even if the sensor reported an invalid distance. */
    public boolean hasFreshFrame() {
        return fresh;
    }

    public boolean hasFreshMeasurement() {
        return hasValidMeasurement() && fresh;
    }

    /** Checks the sensor-to-target gap for a positioning command. */
    public boolean isAtDistance(double targetMeters, double toleranceMeters) {
        return hasValidMeasurement() && Math.abs(distanceMeters - targetMeters) <= toleranceMeters;
    }

    /** Returns false when no valid reading is available. */
    public boolean isObjectWithin(double maxDistanceMeters) {
        return hasValidMeasurement() && distanceMeters <= maxDistanceMeters;
    }
}
