package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class IntakeConstants {
    private IntakeConstants() {}

    public static double INTAKE_VOLTAGE = -5;
    public static double INTAKE_AUTO_VOLTAGE = -5.5;
    public static double INTAKE_MAX_VEL = 45;
    public static double INTAKE_STATOR_CL = 100;
    public static double INTAKE_SUPPLY_CL = 100;
    public static double INTAKE_LOWERLIMIT_CL = 100;
    public static double INTAKE_LOWERTIME_CL = 1;
    public static double INTAKE_CONVEYOR_VOLTAGE = -10;
    public static double INTAKE_CONVEYOR_SLOW_VOLTAGE = -2;
    public static double MAX_UP_ROTATION = 0.275;
    public static double MAX_DOWN_ROTATION = 0.00;
    public static double ARM_KP = 70;
    public static double ARM_KD = 0;
    public static double ARM_KI = 5;
    public static double ARM_KG = 0.45;
    public static double ARM_PEAK_FORWARD_TORQUE_CURRENT = 40;
    public static double ARM_PEAK_REVERSE_TORQUE_CURRENT = 40;
    public static double ARM_FORWARDTHRESH = 0.28;
    public static double ARM_REVERSETHRESH = 0;
    public static double SENSOR_TO_MECHANISM_RATIO = 16;

    public static void updateConstants() {
        INTAKE_VOLTAGE = SmartDashboard.getNumber("Intake Intake Volt", INTAKE_VOLTAGE);
        INTAKE_AUTO_VOLTAGE = SmartDashboard.getNumber("Intake Auto Volt", INTAKE_AUTO_VOLTAGE);
        INTAKE_MAX_VEL = SmartDashboard.getNumber("Intake Max Vel", INTAKE_MAX_VEL);
        INTAKE_STATOR_CL = SmartDashboard.getNumber("Intake Stator CL", INTAKE_STATOR_CL);
        INTAKE_SUPPLY_CL = SmartDashboard.getNumber("Intake Suply CL", INTAKE_SUPPLY_CL);
        INTAKE_LOWERLIMIT_CL = SmartDashboard.getNumber("Intake LowerLimit CL", INTAKE_LOWERLIMIT_CL);
        INTAKE_LOWERTIME_CL = SmartDashboard.getNumber("Intake LowerTime CL", INTAKE_LOWERTIME_CL);
        MAX_UP_ROTATION = SmartDashboard.getNumber("Intake Arm Max Up", MAX_UP_ROTATION);
        MAX_DOWN_ROTATION = SmartDashboard.getNumber("Intake Arm Max Down", MAX_DOWN_ROTATION);
        INTAKE_CONVEYOR_VOLTAGE = SmartDashboard.getNumber("Intake Conveyor Voltage", INTAKE_CONVEYOR_VOLTAGE);
        INTAKE_CONVEYOR_SLOW_VOLTAGE = SmartDashboard.getNumber("Intake Conveyor Slow Voltage", INTAKE_CONVEYOR_SLOW_VOLTAGE);
        ARM_KP = SmartDashboard.getNumber("Intake Arm kP", ARM_KP);
        ARM_KI = SmartDashboard.getNumber("Intake Arm kI", ARM_KI);
        ARM_KD = SmartDashboard.getNumber("Intake Arm kD", ARM_KD);
        ARM_KG = SmartDashboard.getNumber("Intake Arm kG", ARM_KG);
        ARM_PEAK_FORWARD_TORQUE_CURRENT = SmartDashboard.getNumber("Intake Arm Peak Curr For", ARM_PEAK_FORWARD_TORQUE_CURRENT);
        ARM_PEAK_REVERSE_TORQUE_CURRENT = SmartDashboard.getNumber("Intake Arm Peak Curr Rev", ARM_PEAK_REVERSE_TORQUE_CURRENT);
        ARM_FORWARDTHRESH = SmartDashboard.getNumber("Intake Arm For Thresh", ARM_FORWARDTHRESH);
        ARM_REVERSETHRESH = SmartDashboard.getNumber("Intake Arm Rev Thresh", ARM_REVERSETHRESH);
        SENSOR_TO_MECHANISM_RATIO = SmartDashboard.getNumber("Intake Arm Mech Ratio", SENSOR_TO_MECHANISM_RATIO);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Intake Intake Volt", INTAKE_VOLTAGE);
        SmartDashboard.putNumber("Intake Auto Volt", INTAKE_AUTO_VOLTAGE);
        SmartDashboard.putNumber("Intake Max Vel", INTAKE_MAX_VEL);
        SmartDashboard.putNumber("Intake Stator CL", INTAKE_STATOR_CL);
        SmartDashboard.putNumber("Intake Suply CL", INTAKE_SUPPLY_CL);
        SmartDashboard.putNumber("Intake LowerLimit CL", INTAKE_LOWERLIMIT_CL);
        SmartDashboard.putNumber("Intake LowerTime CL", INTAKE_LOWERTIME_CL);
        SmartDashboard.putNumber("Intake Conveyor Voltage", INTAKE_CONVEYOR_VOLTAGE);
        SmartDashboard.putNumber("Intake Conveyor Slow Voltage", INTAKE_CONVEYOR_SLOW_VOLTAGE);
        SmartDashboard.putNumber("Intake Arm Max Up", MAX_UP_ROTATION);
        SmartDashboard.putNumber("Intake Arm Max Down", MAX_DOWN_ROTATION);
        SmartDashboard.putNumber("Intake Arm kP", ARM_KP);
        SmartDashboard.putNumber("Intake Arm kI", ARM_KI);
        SmartDashboard.putNumber("Intake Arm kD", ARM_KD);
        SmartDashboard.putNumber("Intake Arm kG", ARM_KG);
        SmartDashboard.putNumber("Intake Arm Peak Curr For", ARM_PEAK_FORWARD_TORQUE_CURRENT);
        SmartDashboard.putNumber("Intake Arm Peak Curr Rev", ARM_PEAK_REVERSE_TORQUE_CURRENT);
        SmartDashboard.putNumber("Intake Arm For Thresh", ARM_FORWARDTHRESH);
        SmartDashboard.putNumber("Intake Arm Rev Thresh", ARM_REVERSETHRESH);
        SmartDashboard.putNumber("Intake Arm Mech Ratio", SENSOR_TO_MECHANISM_RATIO);
    }
}
