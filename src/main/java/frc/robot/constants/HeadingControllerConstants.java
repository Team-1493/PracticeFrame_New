package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class HeadingControllerConstants {
    private HeadingControllerConstants() {}

    public static double HEADINGCONTROLLER_KP = 8;
    public static double HEADINGCONTROLLER_KD = 0.0;
    public static double HEADINGCONTROLLER_VMAX = 4.0; // rad/s
    public static final double MAX_ALPHA_RAD_PER_SEC_SQ = 8.0;
    public static final double COAST_SECONDS = 0.5;
    public static final double SNAP_SECONDS = 2.0;
    public static double HEADINGCONTROLLER_TOLERANCE = 0.017;
    public static double HEADINGCONTROLLER_RATE_TOLERANCE = 0.03;
    public static double SNAP_AWAY_FROM_WALL_DISTANCE = 1.1;
    public static double SNAP_WALL_SWING_CLEARANCE = 0.9;
    public static double SNAP_FORCED_KP = 4;
    public static double SNAP_FORCED_MIN_RATE = 0.35;

    public static void updateConstants() {
        HEADINGCONTROLLER_KP = SmartDashboard.getNumber("HeadingController kP", HEADINGCONTROLLER_KP);
        HEADINGCONTROLLER_KD = SmartDashboard.getNumber("HeadingController kD", HEADINGCONTROLLER_KD);
        HEADINGCONTROLLER_VMAX = SmartDashboard.getNumber("HeadingController Vmax", HEADINGCONTROLLER_VMAX);
        HEADINGCONTROLLER_TOLERANCE = SmartDashboard.getNumber("HeadingController Tol", HEADINGCONTROLLER_TOLERANCE);
        HEADINGCONTROLLER_RATE_TOLERANCE = SmartDashboard.getNumber("HeadingController Rate Tol", HEADINGCONTROLLER_RATE_TOLERANCE);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("HeadingController kP", HEADINGCONTROLLER_KP);
        SmartDashboard.putNumber("HeadingController kD", HEADINGCONTROLLER_KD);
        SmartDashboard.putNumber("HeadingController Vmax", HEADINGCONTROLLER_VMAX);
        SmartDashboard.putNumber("HeadingController Tol", HEADINGCONTROLLER_TOLERANCE);
        SmartDashboard.putNumber("HeadingController Rate Tol", HEADINGCONTROLLER_RATE_TOLERANCE);
    }
}
