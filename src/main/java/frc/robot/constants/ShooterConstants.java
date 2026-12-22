package frc.robot.constants;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class ShooterConstants {
    private ShooterConstants() {}

    public static double LEADER_KP = 0.9;
    public static double LEADER_KS = 0;
    public static double LEADER_KV = 0.178;
    public static double FEEDER_KP = 1;
    public static double FEEDER_KV = 0.124;
    public static double SHOOTING_VELOCITY = -1;
    public static double CONVEYOR_VELOCITY = 80;
    public static double TOLERANCE = 1e-3;

    public static void updateConstants() {
        LEADER_KP = SmartDashboard.getNumber("Leader KP", LEADER_KP);
        LEADER_KV = SmartDashboard.getNumber("Leader KV", LEADER_KV);
        LEADER_KS = SmartDashboard.getNumber("Leader KS", LEADER_KS);
        CONVEYOR_VELOCITY = SmartDashboard.getNumber("Conveyor Velocity", CONVEYOR_VELOCITY);
        FEEDER_KV = SmartDashboard.getNumber("Feeder KV", FEEDER_KV);
        FEEDER_KP = SmartDashboard.getNumber("Feeder KP", FEEDER_KP);
        SHOOTING_VELOCITY = SmartDashboard.getNumber("Shooting Velocity", SHOOTING_VELOCITY);
    }

    public static void writeConstantsDashboard() {
        SmartDashboard.putNumber("Leader KP", LEADER_KP);
        SmartDashboard.putNumber("Leader KV", LEADER_KV);
        SmartDashboard.putNumber("Leader KS", LEADER_KS);
        SmartDashboard.putNumber("Feeder KV", FEEDER_KV);
        SmartDashboard.putNumber("Feeder KP", FEEDER_KP);
        SmartDashboard.putNumber("Shooting Velocity", SHOOTING_VELOCITY);
        SmartDashboard.putNumber("Conveyor Velocity", CONVEYOR_VELOCITY);
    }
}
