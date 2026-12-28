package frc.robot.subsystems.LaserCan.LaserCanSim;

import java.util.ArrayList;
import java.util.List;

/** Top view of the 2026 welded field, in meters from the blue alliance origin. */
public final class FieldWalls {
    public FieldWalls() {}

    public static List<Wall> create(double offset) {
        var walls = new ArrayList<Wall>();
        // Approximate faces from WPILib's 2026-rebuilt-welded layout, rounded to mm.
        // Positive dashboard offsets move each face into the driving area.
        addRectangle(walls, offset, offset, 16.541 - offset, 8.069 - offset); // Perimeter
        addRectangle(walls, 4.022 - offset, 3.431 - offset, 5.229 + offset, 4.638 + offset); // Blue Hub
        addRectangle(walls, 11.312 - offset, 3.431 - offset, 12.519 + offset, 4.638 + offset); // Red Hub
        return walls;
    }

    private static void addRectangle(List<Wall> walls, double left, double bottom, double right, double top) {
        walls.add(new Wall(left, bottom, right, bottom));
        walls.add(new Wall(right, bottom, right, top));
        walls.add(new Wall(right, top, left, top));
        walls.add(new Wall(left, top, left, bottom));
    }
}
