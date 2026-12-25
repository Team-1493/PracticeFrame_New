package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.LaserCan.FieldWalls;
import frc.robot.subsystems.LaserCan.LaserCanSimulation;
import frc.robot.subsystems.LaserCan.Wall;

class LaserCanSimulationTest {
    private static final String PREFIX = "LaserCAN/Sim/";
    private final LaserCanSimulation sim = new LaserCanSimulation(
        new Transform2d(0.35, 0, Rotation2d.kZero));
    private final Pose2d robot = new Pose2d(3.522, 4, Rotation2d.kZero);

    @BeforeAll
    static void initializeHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void restoreSettings() {
        SmartDashboard.putNumber(PREFIX + "NoiseMm", 2);
        SmartDashboard.putNumber(PREFIX + "PeriodMs", 33);
        SmartDashboard.putNumber(PREFIX + "DropoutPercent", 0);
        SmartDashboard.putBoolean(PREFIX + "Disconnected", false);
    }

    @Test
    void beamStartsAtSensorAndIntersectsFiniteWall() {
        assertEquals(0.15, sim.rayDistance(robot, 0), 1e-9);
        assertEquals(0.11, sim.rayDistance(robot, 0.04), 1e-9);
        var angled = new Pose2d(3.522, 4, Rotation2d.fromDegrees(30));
        assertEquals(0.5 / Math.cos(Math.PI / 6) - 0.35, sim.rayDistance(angled, 0), 1e-9);
        // Above the Blue Hub, the beam reaches the far perimeter instead.
        var above = new Pose2d(3.522, 5.5, Rotation2d.kZero);
        assertEquals(16.541 - 3.522 - 0.35, sim.rayDistance(above, 0), 1e-9);
    }

    @Test
    void ignoresParallelWallsAndHitsOutsideTheSegmentOrBehindTheSensor() {
        var sensor = new Pose2d();
        assertTrue(Double.isNaN(new Wall(1, 1, 2, 1).distanceFrom(sensor)));
        assertTrue(Double.isNaN(new Wall(1, 1, 1, 2).distanceFrom(sensor)));
        assertTrue(Double.isNaN(new Wall(-1, -1, -1, 1).distanceFrom(sensor)));
        assertEquals(1, new Wall(1, 1, 1, 0).distanceFrom(sensor), 1e-9);
    }

    @Test
    void seesBothHubsAndPerimeterWithoutTags() {
        assertEquals(12, FieldWalls.create(0).size());
        var center = new Pose2d(8, 4, Rotation2d.kZero);
        assertEquals(11.312 - 8 - 0.35, sim.rayDistance(center, 0), 1e-9);
        var facingBlue = new Pose2d(8, 4, Rotation2d.kPi);
        assertEquals(8 - 5.229 - 0.35, sim.rayDistance(facingBlue, 0), 1e-9);
        var facingSide = new Pose2d(8, 0.75, Rotation2d.fromDegrees(-90));
        SmartDashboard.putNumber(PREFIX + "NoiseMm", 0);
        sim.sample(facingSide, 0);
        assertEquals(0.40, sim.sample(facingSide, 0.04), 1e-9);
    }

    @Test
    void delaysCapturesAndHoldsBetweenSamples() {
        SmartDashboard.putNumber(PREFIX + "NoiseMm", 0);
        var closer = new Pose2d(3.572, 4, Rotation2d.kZero);
        assertTrue(Double.isNaN(sim.sample(robot, 0)));
        assertTrue(Double.isNaN(sim.sample(closer, 0.02)));
        assertEquals(0.15, sim.sample(closer, 0.04), 1e-9);
        assertEquals(0.15, sim.sample(closer, 0.06), 1e-9);
        assertEquals(0.10, sim.sample(closer, 0.08), 1e-9);
        sim.reset();
        assertTrue(Double.isNaN(sim.sample(robot, 0.10)));
    }

    @Test
    void slowFramesExpireUntilNextDelivery() {
        SmartDashboard.putNumber(PREFIX + "PeriodMs", 200);
        sim.sample(robot, 0);
        assertTrue(Double.isFinite(sim.sample(robot, 0.04)));
        assertTrue(Double.isNaN(sim.sample(robot, 0.14)));
        sim.sample(robot, 0.20);
        assertTrue(Double.isFinite(sim.sample(robot, 0.24)));
    }

    @Test
    void missingReturnsAndDisconnectsInvalidateTheReading() {
        sim.sample(robot, 0);
        double gap = sim.sample(robot, 0.04);
        assertTrue(gap >= 0.148 && gap <= 0.152);
        SmartDashboard.putBoolean(PREFIX + "Disconnected", true);
        assertTrue(Double.isNaN(sim.sample(robot, 0.06)));
        SmartDashboard.putBoolean(PREFIX + "Disconnected", false);
        assertTrue(Double.isNaN(sim.sample(robot, 0.08)));
        assertTrue(Double.isFinite(sim.sample(robot, 0.12)));

        SmartDashboard.putNumber(PREFIX + "DropoutPercent", 100);
        sim.sample(robot, 0.16);
        assertTrue(Double.isNaN(sim.sample(robot, 0.20)));
        SmartDashboard.putNumber(PREFIX + "DropoutPercent", 0);
        sim.sample(new Pose2d(2, 4, Rotation2d.kZero), 0.24);
        assertTrue(Double.isNaN(sim.sample(robot, 0.28)));
    }
}
