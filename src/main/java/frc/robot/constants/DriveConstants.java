package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class DriveConstants {
    private DriveConstants() {}

    public static double TELEOP_kP = 3.45;
    public static double TELEOP_kS = 0;
    public static double TELEOP_kV = 0;
    public static double TELEOP_kA = 0;
    public static double TELEOP_DEADBAND = 0.0025;
    public static double TELEOP_FAST_SCALE_XY = 0.75;
    public static double TELEOP_FAST_SCALE_ROT = 0.6;
    public static double TELEOP_SLOW_SCALE_XY = 0.3;
    public static double TELEOP_SLOW_SCALE_ROT = 0.3;
    public static double SPEED_AT_12_VOLTS = 3.3;
    public static double TELEOP_MAX_ANGULAR_RATE = 1;

    public static double AUTO_kP = 5.5;
    public static double AUTO_kS = 0.5;
    public static double AUTO_kV = 0;
    public static double AUTO_kA = 0;

    public static void updateConstants() {
        TELEOP_kP = SmartDashboard.getNumber("Drive/Teleop kP", TELEOP_kP);
        TELEOP_kS = SmartDashboard.getNumber("Drive/Teleop kS", TELEOP_kS);
        TELEOP_kV = SmartDashboard.getNumber("Drive/Teleop kV", TELEOP_kV);
        TELEOP_kA = SmartDashboard.getNumber("Drive/Teleop kA", TELEOP_kA);
        AUTO_kP = SmartDashboard.getNumber("Drive/Auto kP", AUTO_kP);
        AUTO_kS = SmartDashboard.getNumber("Drive/Auto kS", AUTO_kS);
        AUTO_kV = SmartDashboard.getNumber("Drive/Auto kV", AUTO_kV);
        AUTO_kA = SmartDashboard.getNumber("Drive/Auto kA", AUTO_kA);
        TELEOP_DEADBAND = SmartDashboard.getNumber("Drive/Teleop Deadband", TELEOP_DEADBAND);
        TELEOP_MAX_ANGULAR_RATE = SmartDashboard.getNumber("Drive/Teleop MaxAngRate", TELEOP_MAX_ANGULAR_RATE);
        TELEOP_FAST_SCALE_XY = SmartDashboard.getNumber("Drive/Teleop Fast Scale XY", TELEOP_FAST_SCALE_XY);
        TELEOP_FAST_SCALE_ROT = SmartDashboard.getNumber("Drive/Teleop Fast Scale Rot", TELEOP_FAST_SCALE_ROT);
        TELEOP_SLOW_SCALE_XY = SmartDashboard.getNumber("Drive/Teleop Slow Scale XY", TELEOP_SLOW_SCALE_XY);
        TELEOP_SLOW_SCALE_ROT = SmartDashboard.getNumber("Drive/Teleop Slow Scale Rot", TELEOP_SLOW_SCALE_ROT);
        SPEED_AT_12_VOLTS = SmartDashboard.getNumber("Drive Speed 12V", SPEED_AT_12_VOLTS);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Drive/Teleop kP", TELEOP_kP);
        SmartDashboard.putNumber("Drive/Teleop kS", TELEOP_kS);
        SmartDashboard.putNumber("Drive/Teleop kV", TELEOP_kV);
        SmartDashboard.putNumber("Drive/Teleop kA", TELEOP_kA);
        SmartDashboard.putNumber("Drive/Auto kP", AUTO_kP);
        SmartDashboard.putNumber("Drive/Auto kS", AUTO_kS);
        SmartDashboard.putNumber("Drive/Auto kV", AUTO_kV);
        SmartDashboard.putNumber("Drive/Auto kA", AUTO_kA);
        SmartDashboard.putNumber("Drive/Teleop Deadband", TELEOP_DEADBAND);
        SmartDashboard.putNumber("Drive/Teleop MaxAngRate", TELEOP_MAX_ANGULAR_RATE);
        SmartDashboard.putNumber("Drive/Teleop Fast Scale XY", TELEOP_FAST_SCALE_XY);
        SmartDashboard.putNumber("Drive/Teleop Fast Scale Rot", TELEOP_FAST_SCALE_ROT);
        SmartDashboard.putNumber("Drive/Teleop Slow Scale XY", TELEOP_SLOW_SCALE_XY);
        SmartDashboard.putNumber("Drive/Teleop Slow Scale Rot", TELEOP_SLOW_SCALE_ROT);
        SmartDashboard.putNumber("Drive/Teleop Speed 12V", SPEED_AT_12_VOLTS);
    }
}
