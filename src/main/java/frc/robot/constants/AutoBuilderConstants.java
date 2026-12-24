package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class AutoBuilderConstants {
    private AutoBuilderConstants() {}

    public static double AUTOBUILDER_XY_kP = 5;
    public static double AUTOBUILDER_XY_kD = 0;
    public static double AUTOBUILDER_XY_kI = 0;
    public static double AUTOBUILDER_THETA_kP = 5;
    public static double AUTOBUILDER_THETA_kD = 0;
    public static double AUTOBUILDER_THETA_kI = 0;

    public static void updateConstants() {
        AUTOBUILDER_XY_kP = SmartDashboard.getNumber("AutoBuilder XY_kP", AUTOBUILDER_XY_kP);
        AUTOBUILDER_XY_kD = SmartDashboard.getNumber("AutoBuilder XY_kD", AUTOBUILDER_XY_kD);
        AUTOBUILDER_XY_kI = SmartDashboard.getNumber("AutoBuilder XY_kI", AUTOBUILDER_XY_kI);
        AUTOBUILDER_THETA_kP = SmartDashboard.getNumber("AutoBuilder THETA_kP", AUTOBUILDER_THETA_kP);
        AUTOBUILDER_THETA_kD = SmartDashboard.getNumber("AutoBuilder THETA_kD", AUTOBUILDER_THETA_kD);
        AUTOBUILDER_THETA_kI = SmartDashboard.getNumber("AutoBuilder THETA_kI", AUTOBUILDER_THETA_kI);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("AutoBuilder XY_kP", AUTOBUILDER_XY_kP);
        SmartDashboard.putNumber("AutoBuilder XY_kD", AUTOBUILDER_XY_kD);
        SmartDashboard.putNumber("AutoBuilder XY_kI", AUTOBUILDER_XY_kI);
        SmartDashboard.putNumber("AutoBuilder THETA_kP", AUTOBUILDER_THETA_kP);
        SmartDashboard.putNumber("AutoBuilder THETA_kD", AUTOBUILDER_THETA_kD);
        SmartDashboard.putNumber("AutoBuilder THETA_kI", AUTOBUILDER_THETA_kI);
    }
}
