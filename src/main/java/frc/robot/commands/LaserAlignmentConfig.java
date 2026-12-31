package frc.robot.commands;

import java.util.Objects;

import frc.robot.subsystems.LaserCan.LaserCanSubsystem;

/**
 * Optional final approach to a flat surface perpendicular to the goal heading.
 * Distances are meters. targetDistance is the gap from the forward-facing sensor,
 * handoffDistance is the distance before the final robot pose, and maxSpeed is m/s.
 */
public record LaserAlignmentConfig(
        LaserCanSubsystem sensor, double targetDistance, double handoffDistance,
        double tolerance, double maxSpeed) {
    /** Default wall approach: 25 cm handoff, 1 cm tolerance, 0.5 m/s final speed. */
    public LaserAlignmentConfig(LaserCanSubsystem sensor, double targetDistance) {
        this(sensor, targetDistance, 0.25, 0.01, 0.5);
    }

    public LaserAlignmentConfig {
        Objects.requireNonNull(sensor, "sensor");
        requirePositive(targetDistance, "targetDistance");
        requirePositive(handoffDistance, "handoffDistance");
        requirePositive(tolerance, "tolerance");
        requirePositive(maxSpeed, "maxSpeed");
        if (tolerance >= targetDistance || tolerance >= handoffDistance) {
            throw new IllegalArgumentException("Tolerance must be smaller than both distances");
        }
    }

    private static void requirePositive(double value, String name) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException(name + " must be finite and positive");
        }
    }
}
