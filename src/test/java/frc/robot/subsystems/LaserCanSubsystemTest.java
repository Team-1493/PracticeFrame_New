package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import au.grapplerobotics.LaserCan;
import au.grapplerobotics.simulation.MockLaserCan;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.LaserCan.LaserCanFrameMonitor;
import frc.robot.subsystems.LaserCan.LaserCanSubsystem;

class LaserCanSubsystemTest {
    private final MockLaserCan sensor = new MockLaserCan();
    private LaserCanSubsystem subsystem;

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @BeforeEach
    void setUp() {
        sensor.getMeasurement().is_long = true;
        subsystem = new LaserCanSubsystem(sensor);
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterSubsystem(subsystem);
    }

    @Test
    void configuresShortRangeAndCenteredFullField() {
        var measurement = sensor.getMeasurement();
        assertFalse(measurement.is_long);
        assertEquals(33, measurement.budget_ms);
        assertEquals(8, measurement.roi.x);
        assertEquals(8, measurement.roi.y);
        assertEquals(16, measurement.roi.w);
        assertEquals(16, measurement.roi.h);
    }

    @Test
    void convertsMillimetersAndIncludesTheDetectionBoundary() {
        sensor.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT, 375, 0);
        subsystem.periodic();
        assertTrue(subsystem.hasValidMeasurement());
        assertEquals(0.375, subsystem.getDistanceMeters(), 1e-9);
        assertTrue(subsystem.isObjectWithin(0.375));
        assertFalse(subsystem.isObjectWithin(0.374));
    }

    @Test
    void checksBothSidesOfTheTargetAndRejectsLongRange() {
        sensor.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT, 500, 0);
        subsystem.periodic();
        assertTrue(subsystem.isAtDistance(0.51, 0.02));
        assertFalse(subsystem.isAtDistance(0.53, 0.02));
        assertFalse(subsystem.isAtDistance(0.47, 0.02));

        sensor.getMeasurement().is_long = true;
        subsystem.periodic();
        assertUnavailable();
    }

    @Test
    void clearsInvalidOrMissingReadingsAndRecovers() {
        assertUnavailable();
        subsystem.periodic(); // The mock starts with zero distance.
        assertUnavailable();
        sensor.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT, 200, 0);
        subsystem.periodic();
        assertTrue(subsystem.isObjectWithin(0.3));

        sensor.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_WEAK_SIGNAL, 200, 0);
        subsystem.periodic();
        assertUnavailable();

        sensor.setMeasurementPartialSim(LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT, 250, 0);
        subsystem.periodic();
        assertEquals(0.25, subsystem.getDistanceMeters(), 1e-9);
        sensor.setMeasurementFullSim(null);
        subsystem.periodic();
        assertUnavailable();
    }

    @Test
    void measurementFrameAgeHandlesLossAndCanClockWrap() {
        assertFalse(LaserCanFrameMonitor.isRecent(-1, 0));
        assertTrue(LaserCanFrameMonitor.isRecent(200, 300));
        assertFalse(LaserCanFrameMonitor.isRecent(200, 301));
        assertTrue(LaserCanFrameMonitor.isRecent(0xffff_fff0L, 32));
        assertFalse(LaserCanFrameMonitor.isRecent(0xffff_fff0L, 100));
    }

    private void assertUnavailable() {
        assertFalse(subsystem.hasValidMeasurement());
        assertTrue(Double.isNaN(subsystem.getDistanceMeters()));
        assertFalse(subsystem.isAtDistance(0.5, 0.02));
        assertFalse(subsystem.isObjectWithin(0.3));
    }
}
