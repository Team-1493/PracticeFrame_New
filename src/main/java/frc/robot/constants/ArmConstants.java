package frc.robot.constants;

/** Angles are degrees above horizontal. Positive motor output must raise the arm. */
public final class ArmConstants {
    private ArmConstants() {}

    public static final int MOTOR_ID = 10; 
    public static final int ENCODER_ID = 10; // Placeholder. CANcoders and Talons have separate ID spaces.
    public static final boolean MOTOR_CLOCKWISE_POSITIVE = false;
    public static final boolean ENCODER_CLOCKWISE_POSITIVE = false;
    public static final int BOTTOM_DIO = 0;
    public static final int TOP_DIO = 1;
    public static final boolean SWITCH_ACTIVE_HIGH = true; // NC to ground, opens at a stop.
    public static final double MAGNET_OFFSET_ROTATIONS = Double.NaN; // Set horizontal to 0 before enabling hardware.

    public static final double REDUCTION = 16.0;
    public static final double BOTTOM_STOP = -45.0;
    public static final double TOP_STOP = 90.0;
    public static final double REVERSE_LIMIT = -43.0;
    public static final double FORWARD_LIMIT = 88.0;
    public static final double APPROACH = -40.0;
    public static final double TOP_TARGET = 85.0;
    public static final double TOLERANCE = 1.0;

    public static final double BOTTOM_SWITCH_EXPECTED_DEGREES = BOTTOM_STOP + 0.25;
    public static final double ZERO_FAULT_DEGREES = 2.0;
    public static final double SETTLED_SPEED_DEG_PER_SEC = 3.0;
    public static final double SETTLE_SECONDS = 0.10;

    // Initial estimates for a uniform 24-inch, 10-pound arm. Verify on the robot.
    public static final double LENGTH_METERS = 24 * 0.0254;
    public static final double MASS_KG = 10 * 0.45359237;
    public static final double KG_VOLTS = 1.09; // 12 V * (m g L/2) / (16 * 9.37 Nm) for the X60 FOC model
    public static final double PRESS_AMPS = 3.0; // Additional downward torque, only after confirmed contact.
}
