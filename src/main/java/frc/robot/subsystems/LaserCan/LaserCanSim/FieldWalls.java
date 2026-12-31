package frc.robot.subsystems.LaserCan.LaserCanSim;

import java.util.ArrayList;
import java.util.List;

/** Top view of the 2026 welded field, in meters from the blue alliance origin. */
public final class FieldWalls {
    public static final double BLUE_HUB_FACE_X = 4.022;
    public static final double BLUE_HUB_TARGET_Y = 4.035;

    public FieldWalls() {}

    public static List<Wall> create(double offset) {
        var walls = new ArrayList<Wall>();

        // Field perimeter
        addRectangle(walls, offset, offset,
                     16.541 - offset, 8.069 - offset);

        // Blue Hub - face closest to Blue Driver Station
        walls.add(new Wall(
            BLUE_HUB_FACE_X - offset, 3.431,
            BLUE_HUB_FACE_X - offset, 4.638));

        // Red Hub - face closest to Red Driver Station
        walls.add(new Wall(
            12.519 + offset, 3.431,
            12.519 + offset, 4.638));

        return walls;
    }

    private static void addRectangle(List<Wall> walls, double left, double bottom, double right, double top) {
        walls.add(new Wall(left, bottom, right, bottom));
        walls.add(new Wall(right, bottom, right, top));
        walls.add(new Wall(right, top, left, top));
        walls.add(new Wall(left, top, left, bottom));
    }
}
