package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class FollowerConstants {
    private FollowerConstants() {}

    public static double FORWARD_KP = 3;
    public static double FORWARD_KD = 0;
    public static double FORWARD_KI = 0.0;

    public static double STRAFE_KP = 3;
    public static double STRAFE_KD = 0.0;
    public static double STRAFE_KI = 0.0;

    public static double YAW_KP = 3;
    public static double YAW_KD = 0;
    public static double YAW_KI = 0.0;
    public static double YAW_TRAPEZOIDAL_MAX_VEL = 2.0;
    public static double YAW_TRAPEZOIDAL_MAX_ACC = 2.0;

    public static void updateConstants() {
        FORWARD_KP = SmartDashboard.getNumber("Follower ForwardKP", FORWARD_KP);
        FORWARD_KD = SmartDashboard.getNumber("Follower ForwardKD", FORWARD_KD);
        FORWARD_KI = SmartDashboard.getNumber("Follower ForwardKI", FORWARD_KI);
        STRAFE_KI = SmartDashboard.getNumber("Follower StrafeKI", STRAFE_KI);
        STRAFE_KP = SmartDashboard.getNumber("Follower StrafeKP", STRAFE_KP);
        STRAFE_KD = SmartDashboard.getNumber("Follower StrafeKD", STRAFE_KD);
        YAW_KP = SmartDashboard.getNumber("Follower YawKP", YAW_KP);
        YAW_KD = SmartDashboard.getNumber("Follower YawKD", YAW_KD);
        YAW_KI = SmartDashboard.getNumber("Follower YawKI", YAW_KI);
        YAW_TRAPEZOIDAL_MAX_VEL = SmartDashboard.getNumber("Follower Yaw max vel", YAW_TRAPEZOIDAL_MAX_VEL);
        YAW_TRAPEZOIDAL_MAX_ACC = SmartDashboard.getNumber("Follower Yaw max acc", YAW_TRAPEZOIDAL_MAX_ACC);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Follower ForwardKP", FORWARD_KP);
        SmartDashboard.putNumber("Follower ForwardKD", FORWARD_KD);
        SmartDashboard.putNumber("Follower ForwardKI", FORWARD_KI);
        SmartDashboard.putNumber("Follower StrafeKP", STRAFE_KP);
        SmartDashboard.putNumber("Follower StrafeKD", STRAFE_KD);
        SmartDashboard.putNumber("Follower StrafeKI", STRAFE_KI);
        SmartDashboard.putNumber("Follower YawKP", YAW_KP);
        SmartDashboard.putNumber("Follower YawKD", YAW_KD);
        SmartDashboard.putNumber("Follower YawKI", YAW_KI);
        SmartDashboard.putNumber("Follower Yaw max vel", YAW_TRAPEZOIDAL_MAX_VEL);
        SmartDashboard.putNumber("Follower Yaw max acc", YAW_TRAPEZOIDAL_MAX_ACC);
    }
}
