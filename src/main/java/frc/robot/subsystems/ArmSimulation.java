package frc.robot.subsystems;

import static frc.robot.constants.ArmConstants.*;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

final class ArmSimulation {
    private final DCMotor kraken = DCMotor.getKrakenX60Foc(1);
    private final SingleJointedArmSim arm = new SingleJointedArmSim(kraken, REDUCTION,
            SingleJointedArmSim.estimateMOI(LENGTH_METERS, MASS_KG), LENGTH_METERS,
            Math.toRadians(BOTTOM_STOP), Math.toRadians(TOP_STOP), true, Math.toRadians(BOTTOM_STOP));
    private final TalonFXSimState rotor;
    private final CANcoderSimState shaft;
    private final DIOSim bottom;
    private final DIOSim top;
    private final Mechanism2d display = new Mechanism2d(1.5, 1.5);
    private final MechanismLigament2d link = display.getRoot("Pivot", 0.6, 0.7)
            .append(new MechanismLigament2d("Arm", LENGTH_METERS, BOTTOM_STOP));

    ArmSimulation(TalonFX motor, CANcoder encoder, DigitalInput lower, DigitalInput upper) {
        rotor = motor.getSimState();
        rotor.setMotorType(TalonFXSimState.MotorType.KrakenX60);
        shaft = encoder.getSimState();
        shaft.setMagnetHealth(MagnetHealthValue.Magnet_Green);
        bottom = new DIOSim(lower);
        top = new DIOSim(upper);
        SmartDashboard.putData("Arm/Simulation", display);
        writeSensors();
    }

    void update(ArmController.Mode mode) {
        rotor.setSupplyVoltage(RobotController.getBatteryVoltage());
        shaft.setSupplyVoltage(RobotController.getBatteryVoltage());
        boolean coast = mode == ArmController.Mode.DROPPING || mode == ArmController.Mode.RESTING;
        // A zero-voltage plant input models braking. Match the back EMF for free coast.
        arm.setInputVoltage(coast ? kraken.getVoltage(0, arm.getVelocityRadPerSec() * REDUCTION)
                : rotor.getMotorVoltage());
        arm.update(0.020);
        writeSensors();
    }

    private void writeSensors() {
        double turns = Units.radiansToRotations(arm.getAngleRads());
        double rps = Units.radiansToRotations(arm.getVelocityRadPerSec());
        rotor.setRawRotorPosition(turns * REDUCTION);
        rotor.setRotorVelocity(rps * REDUCTION);
        shaft.setRawPosition(turns);
        shaft.setVelocity(rps);
        bottom.setValue(arm.hasHitLowerLimit() == SWITCH_ACTIVE_HIGH);
        top.setValue(arm.hasHitUpperLimit() == SWITCH_ACTIVE_HIGH);
        link.setAngle(turns * 360);
    }
}
