package frc.robot.subsystems;

import static frc.robot.constants.ArmConstants.*;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public final class ArmSystem extends SubsystemBase {
    public enum Preset {
        BOTTOM(APPROACH), HORIZONTAL(0), SIXTY(60), TOP(TOP_TARGET);

        public final double degrees;
        Preset(double degrees) { this.degrees = degrees; }
    }

    private final TalonFX motor = new TalonFX(MOTOR_ID);
    private final CANcoder encoder = new CANcoder(ENCODER_ID);
    private final DigitalInput bottom = new DigitalInput(BOTTOM_DIO);
    private final DigitalInput top = new DigitalInput(TOP_DIO);
    private final ArmController controller = new ArmController();
    private final MotionMagicVoltage move = new MotionMagicVoltage(0).withEnableFOC(true);
    private final NeutralOut neutral = new NeutralOut();
    private final CoastOut coast = new CoastOut();
    // Only the seated, downward torque request may pass the -43 degree position limit.
    private final TorqueCurrentFOC press = new TorqueCurrentFOC(-PRESS_AMPS)
            .withMaxAbsDutyCycle(0.05).withIgnoreSoftwareLimits(true).withUpdateFreqHz(0);
    private final ArmSimulation simulation;
    private final boolean configured;
    private ArmController.Inputs inputs;

    public ArmSystem() {
        boolean sim = RobotBase.isSimulation();
        simulation = sim ? new ArmSimulation(motor, encoder, bottom, top) : null;
        configured = configure(sim);
        if (!configured) DriverStation.reportError("Arm disabled. Check CAN configuration and magnet offset.", false);
    }

    private boolean configure(boolean sim) {
        if (!sim && !Double.isFinite(MAGNET_OFFSET_ROTATIONS)) return false;
        var sensor = new CANcoderConfiguration();
        sensor.MagnetSensor.SensorDirection = !sim && ENCODER_CLOCKWISE_POSITIVE
                ? SensorDirectionValue.Clockwise_Positive : SensorDirectionValue.CounterClockwise_Positive;
        sensor.MagnetSensor.MagnetOffset = sim ? 0 : MAGNET_OFFSET_ROTATIONS;
        sensor.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.5; // Wrap at +/-180 degrees.
        if (!encoder.getConfigurator().apply(sensor).isOK()) return false;

        var cfg = new TalonFXConfiguration();
        cfg.MotorOutput.Inverted = !sim && MOTOR_CLOCKWISE_POSITIVE
                ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
        cfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        cfg.Feedback.FeedbackRemoteSensorID = ENCODER_ID;
        cfg.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        cfg.Feedback.RotorToSensorRatio = REDUCTION;
        cfg.Feedback.SensorToMechanismRatio = 1;
        cfg.Slot0.GravityType = GravityTypeValue.Arm_Cosine;
        cfg.Slot0.kG = KG_VOLTS;
        cfg.Slot0.kP = 50;
        cfg.Slot0.kD = 6;
        cfg.Slot0.kV = 1.98;
        cfg.Slot0.kA = 0.28;
        cfg.MotionMagic.MotionMagicCruiseVelocity = 0.25; // mechanism turns/sec
        cfg.MotionMagic.MotionMagicAcceleration = 0.45;
        cfg.CurrentLimits.StatorCurrentLimitEnable = true;
        cfg.CurrentLimits.StatorCurrentLimit = 60;
        cfg.CurrentLimits.SupplyCurrentLimitEnable = true;
        cfg.CurrentLimits.SupplyCurrentLimit = 35;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ForwardSoftLimitThreshold = FORWARD_LIMIT / 360;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        cfg.SoftwareLimitSwitch.ReverseSoftLimitThreshold = REVERSE_LIMIT / 360;
        return motor.getConfigurator().apply(cfg).isOK()
                && BaseStatusSignal.setUpdateFrequencyForAll(100, encoder.getPosition(),
                        encoder.getVelocity(), encoder.getAbsolutePosition(),
                        motor.getPosition(), motor.getVelocity()).isOK();
    }

    /** Holds until interrupted. The pressure input is only used for BOTTOM. */
    public Command hold(Preset preset, BooleanSupplier pressureRequested) {
        return startRun(() -> {
            controller.start();
            SmartDashboard.putString("Arm/Preset", preset.name());
        }, () -> drive(preset, pressureRequested.getAsBoolean()))
                .until(() -> controller.mode() == ArmController.Mode.FAULT)
                .finallyDo(this::stop)
                .withName("Arm " + preset);
    }

    public Command hold(Preset preset) {
        return hold(preset, () -> false);
    }

    private void drive(Preset preset, boolean pressureRequested) {
        var mode = controller.update(inputs, preset == Preset.BOTTOM, pressureRequested, Timer.getFPGATimestamp());
        StatusCode status = switch (mode) {
            case POSITION -> motor.setControl(move.withPosition(preset.degrees / 360)
                    .withLimitForwardMotion(inputs.top()).withLimitReverseMotion(inputs.bottom()));
            case DROPPING, RESTING -> motor.setControl(coast);
            case PRESSING -> motor.setControl(press);
            default -> motor.setControl(neutral);
        };
        if (!status.isOK()) controller.fail("Motor command failed " + status);
        if (controller.mode() == ArmController.Mode.FAULT) {
            DriverStation.reportError(controller.fault(), false);
        }
    }

    private void stop() {
        controller.stop();
        motor.setControl(neutral);
    }

    @Override
    public void periodic() {
        var position = motor.getPosition(false);
        var velocity = motor.getVelocity(false);
        var absolute = encoder.getAbsolutePosition(false);
        var magnet = encoder.getMagnetHealth(false);
        var invalid = motor.getFault_RemoteSensorDataInvalid(false);
        var outOfSync = motor.getFault_FusedSensorOutOfSync(false);
        var unlicensed = motor.getFault_UsingFusedCANcoderWhileUnlicensed(false);
        boolean healthy = configured
                && BaseStatusSignal.refreshAll(position, velocity, absolute, magnet, invalid, outOfSync, unlicensed).isOK()
                && position.getTimestamp().getLatency() < 0.1 && velocity.getTimestamp().getLatency() < 0.1
                && absolute.getTimestamp().getLatency() < 0.1
                && magnet.getValue() == MagnetHealthValue.Magnet_Green
                && !invalid.getValue() && !outOfSync.getValue() && !unlicensed.getValue();
        inputs = new ArmController.Inputs(position.getValueAsDouble() * 360, absolute.getValueAsDouble() * 360,
                velocity.getValueAsDouble() * 360, bottom.get() == SWITCH_ACTIVE_HIGH,
                top.get() == SWITCH_ACTIVE_HIGH, healthy);
        controller.checkBottom(inputs, Timer.getFPGATimestamp());
        SmartDashboard.putNumber("Arm/Encoder disagreement degrees", inputs.disagreementDegrees());
        SmartDashboard.putString("Arm/Verification status", controller.zeroStatus().name());
        SmartDashboard.putBoolean("Arm/Zero verified", controller.zeroStatus() == ArmController.ZeroStatus.VERIFIED);
        SmartDashboard.putBoolean("Arm/Calibration warning", controller.zeroStatus() == ArmController.ZeroStatus.WARNING);
        SmartDashboard.putNumber("Arm/Last bottom angle", controller.lastBottomAngle());
        SmartDashboard.putNumber("Arm/Zero error degrees", controller.zeroErrorDegrees());
        SmartDashboard.putBoolean("Arm/Feedback healthy", healthy);
        SmartDashboard.putNumber("Arm/Degrees", inputs.degrees());
        SmartDashboard.putNumber("Arm/Degrees per second", inputs.degreesPerSecond());
        SmartDashboard.putNumber("Arm/Absolute degrees", inputs.absoluteDegrees());
        SmartDashboard.putBoolean("Arm/Bottom switch", inputs.bottom());
        SmartDashboard.putBoolean("Arm/Top switch", inputs.top());
        SmartDashboard.putString("Arm/Mode", controller.mode().name());
        SmartDashboard.putString("Arm/Fault", controller.fault());
        SmartDashboard.putNumber("Arm/Stator amps", motor.getStatorCurrent().getValueAsDouble());
    }

    @Override
    public void simulationPeriodic() {
        simulation.update(controller.mode());
    }
}
