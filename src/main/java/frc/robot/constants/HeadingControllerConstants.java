package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class HeadingControllerConstants {
    private HeadingControllerConstants() {}

    public static double HEADINGCONTROLLER_KP = 8;
    public static double HEADINGCONTROLLER_KD = 0.0;
    public static double HEADINGCONTROLLER_VMAX = 4.0; // rad/s
    public static double COAST_SECONDS = 0.5;
    public static double SNAP_SECONDS = 2.0;


    public static void updateConstants() {
        HEADINGCONTROLLER_KP = SmartDashboard.getNumber("Constants/HeadCont/Heading kP", HEADINGCONTROLLER_KP);
        HEADINGCONTROLLER_KD = SmartDashboard.getNumber("Constants/HeadCont/Heading kD", HEADINGCONTROLLER_KD);
        double maxRate = SmartDashboard.getNumber("Constants/HeadCont/Heading Vmax", HEADINGCONTROLLER_VMAX);
        // Phoenix interprets a nonpositive limit as uncapped. Keep the last valid limit.
        if (Double.isFinite(maxRate) && maxRate > 0) {
            HEADINGCONTROLLER_VMAX = maxRate;
        } else {
            SmartDashboard.putNumber("Constants/HeadCont/Heading Vmax", HEADINGCONTROLLER_VMAX);
        }
        COAST_SECONDS = SmartDashboard.getNumber("Constants/HeadCont/Heading Coast Seconds", COAST_SECONDS);
        SNAP_SECONDS = SmartDashboard.getNumber("Constants/HeadCont/Heading Snap Seconds", SNAP_SECONDS);

    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Constants/HeadCont/Heading kP", HEADINGCONTROLLER_KP);
        SmartDashboard.putNumber("Constants/HeadCont/Heading kD", HEADINGCONTROLLER_KD);
        SmartDashboard.putNumber("Constants/HeadCont/Heading Vmax", HEADINGCONTROLLER_VMAX);
        SmartDashboard.putNumber("Constants/HeadCont/Heading Coast Seconds", COAST_SECONDS);
        SmartDashboard.putNumber("Constants/HeadCont/Heading Snap Seconds", SNAP_SECONDS);
    }
}
