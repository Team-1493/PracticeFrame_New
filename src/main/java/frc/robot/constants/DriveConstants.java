package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class DriveConstants {
    private DriveConstants() {}

    public static double TELEOP_FAST_SCALE_XY = 0.75;
    public static double TELEOP_FAST_SCALE_ROT = 0.6;
    public static double TELEOP_SLOW_SCALE_XY = 0.3;
    public static double TELEOP_SLOW_SCALE_ROT = 0.3;
    public static double TELEOP_MAX_ANGULAR_RATE = 4.7;
    public static double SPEED_AT_12_VOLTS = 3.3;
    public static double TELEOP_DEADBAND = 0.02;


    public static double TELEOP_kP = 0.1;//3.45;
    public static double TELEOP_kS = 0;
    public static double TELEOP_kV = 0.124;//0;
    public static double TELEOP_kA = 0;

    public static double AUTO_kP = 0.1;//5.5;
    public static double AUTO_kS = 0;//0.5;
    public static double AUTO_kV = 0.124;//0;
    public static double AUTO_kA = 0;

    public static void updateConstants() {
        TELEOP_kP = SmartDashboard.getNumber("Constants/Drive/Teleop kP", TELEOP_kP);
        TELEOP_kS = SmartDashboard.getNumber("Constants/Drive/Teleop kS", TELEOP_kS);
        TELEOP_kV = SmartDashboard.getNumber("Constants/Drive/Teleop kV", TELEOP_kV);
        TELEOP_kA = SmartDashboard.getNumber("Constants/Drive/Teleop kA", TELEOP_kA);
        AUTO_kP = SmartDashboard.getNumber("Constants/Drive/Auto kP", AUTO_kP);
        AUTO_kS = SmartDashboard.getNumber("Constants/Drive/Auto kS", AUTO_kS);
        AUTO_kV = SmartDashboard.getNumber("Constants/Drive/Auto kV", AUTO_kV);
        AUTO_kA = SmartDashboard.getNumber("Constants/Drive/Auto kA", AUTO_kA);
        TELEOP_DEADBAND = SmartDashboard.getNumber("Constants/Drive/Teleop Deadband", TELEOP_DEADBAND);
        TELEOP_MAX_ANGULAR_RATE = SmartDashboard.getNumber("Constants/Drive/Teleop MaxAngRate", TELEOP_MAX_ANGULAR_RATE);
        TELEOP_FAST_SCALE_XY = SmartDashboard.getNumber("Constants/Drive/Teleop Fast Scale XY", TELEOP_FAST_SCALE_XY);
        TELEOP_FAST_SCALE_ROT = SmartDashboard.getNumber("Constants/Drive/Teleop Fast Scale Rot", TELEOP_FAST_SCALE_ROT);
        TELEOP_SLOW_SCALE_XY = SmartDashboard.getNumber("Constants/Drive/Teleop Slow Scale XY", TELEOP_SLOW_SCALE_XY);
        TELEOP_SLOW_SCALE_ROT = SmartDashboard.getNumber("Constants/Drive/Teleop Slow Scale Rot", TELEOP_SLOW_SCALE_ROT);
        SPEED_AT_12_VOLTS = SmartDashboard.getNumber("Constants/Drive/Teleop Speed 12V", SPEED_AT_12_VOLTS);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Constants/Drive/Teleop kP", TELEOP_kP);
        SmartDashboard.putNumber("Constants/Drive/Teleop kS", TELEOP_kS);
        SmartDashboard.putNumber("Constants/Drive/Teleop kV", TELEOP_kV);
        SmartDashboard.putNumber("Constants/Drive/Teleop kA", TELEOP_kA);
        SmartDashboard.putNumber("Constants/Drive/Auto kP", AUTO_kP);
        SmartDashboard.putNumber("Constants/Drive/Auto kS", AUTO_kS);
        SmartDashboard.putNumber("Constants/Drive/Auto kV", AUTO_kV);
        SmartDashboard.putNumber("Constants/Drive/Auto kA", AUTO_kA);
        SmartDashboard.putNumber("Constants/Drive/Teleop Deadband", TELEOP_DEADBAND);
        SmartDashboard.putNumber("Constants/Drive/Teleop MaxAngRate", TELEOP_MAX_ANGULAR_RATE);
        SmartDashboard.putNumber("Constants/Drive/Teleop Fast Scale XY", TELEOP_FAST_SCALE_XY);
        SmartDashboard.putNumber("Constants/Drive/Teleop Fast Scale Rot", TELEOP_FAST_SCALE_ROT);
        SmartDashboard.putNumber("Constants/Drive/Teleop Slow Scale XY", TELEOP_SLOW_SCALE_XY);
        SmartDashboard.putNumber("Constants/Drive/Teleop Slow Scale Rot", TELEOP_SLOW_SCALE_ROT);
        SmartDashboard.putNumber("Constants/Drive/Teleop Speed 12V", SPEED_AT_12_VOLTS);
    }
}
