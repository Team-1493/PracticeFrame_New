package frc.robot.subsystems.LaserCan.LaserCanSim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

public /** A finite wall segment with both endpoints in field coordinates (meters). */
record Wall(double x1, double y1, double x2, double y2) {
    private static final double EPSILON = 1e-9;

    /** Distance along the beam, or NaN if the beam misses this wall. */
    public double distanceFrom(Pose2d sensor) {
        // In sensor coordinates the beam points along +X, so we look for Y = 0.
        var rotation = sensor.getRotation().unaryMinus();
        var a = new Translation2d(x1, y1).minus(sensor.getTranslation()).rotateBy(rotation);
        var b = new Translation2d(x2, y2).minus(sensor.getTranslation()).rotateBy(rotation);

        double deltaY = b.getY() - a.getY();
        if (Math.abs(deltaY) < EPSILON) return Double.NaN; // Parallel to the beam.

        // A fraction of 0 is endpoint A, 1 is B. Include corners despite rounding.
        double fraction = -a.getY() / deltaY;
        if (fraction < -EPSILON || fraction > 1 + EPSILON) return Double.NaN;

        double x = a.getX() + fraction * (b.getX() - a.getX());
        return x > EPSILON ? x : Double.NaN; // Ignore hits at or behind the sensor.
    }
}
