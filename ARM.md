# Arm setup and operation

The arm uses one Kraken X60, 16 motor turns per shaft turn and a 1:1 pivot CANcoder.
Horizontal is 0° and positive motion raises the arm. The physical stops are −45° and +90°.
Phoenix Pro FusedCANcoder supplies the Motion Magic feedback. The absolute encoder also
provides a separate position check. There is no startup homing move.

## Operator Xbox controller on USB port 1

| Control | Action |
| --- | --- |
| D-pad up | Hold 85°, with an 88° forward software limit |
| D-pad left | Hold 60° |
| D-pad right | Hold horizontal |
| D-pad down | Move toward −40°, then coast to the −45° stop |
| Right bumper held in bottom mode | Apply 3 A downward torque current after contact is confirmed |
| Right bumper released | Return to unpowered rest in bottom mode |
| B | Cancel the arm command and request neutral with brake |

Presets remain active after releasing the D-pad. Selecting another preset interrupts the
previous one. Disabling or disconnecting the operator controller ends the command.
**Neutral brake cannot support a stationary arm against gravity.** Keep clear of the travel arc.

The lower and upper switches inhibit motion toward their respective stops in position mode.
The Talon also limits reverse motion at −43°. During the final drop, the motor coasts.
To press, the lower switch must be active, both readings must be within 1° of −45° and
speed must stay below 3°/s for 100 ms. The upper switch must be inactive. Only this
downward torque request overrides Phoenix software limits, with a 5% duty cap.
Loss of contact, contradictory switches, invalid feedback or a one-second drop timeout
cancels output and records a fault. Resolve the cause and select a preset again.

## Before enabling hardware

1. Support the arm mechanically and keep the robot disabled. Check the default CAN bus,
   TalonFX ID 10 and the placeholder CANcoder ID 10. Different device types may share
   the number. Confirm Phoenix Pro is active. Set the actual IDs in
   [ArmConstants.java](src/main/java/frc/robot/ArmConstants.java).
2. Connect the two magnetic switches to the roboRIO, bottom DIO 0 and top DIO 1.
   The defaults expect normally closed contacts to ground that open at the stop.
   Check voltage compatibility and polarity. Change the constants to match the hardware.
   These are software interlocks sampled by the robot loop. No CANifier is required.
3. In Phoenix Tuner X verify the direction of each device. Set the two direction flags so
   positive output raises the arm and both readings increase upward. Determine the signed
   magnet offset in rotations that makes horizontal zero. Replace the NaN placeholder
   in ArmConstants. The code writes the offset and direction to the CANcoder at startup.
   With the placeholder still present, RobotContainer skips the real arm completely.
4. Redeploy with the robot disabled. Check the Arm dashboard angles, switch states and
   feedback health across the supported travel. Verify each switch actuates only near
   its own stop. Test moves away from the stops before trying the bottom drop.
5. Validate gains, profile, stopping distances, stator current and temperature with short,
   supervised moves. The uniform 24 in, 10 lb model needs roughly 44 A stator current
   at horizontal before losses. Avoid prolonged holds until you measure the real load.
   Verify the lower stop can take the drop and the extra torque before testing the bumper.

## Desktop simulation

Run `./gradlew simulateJava` with an Xbox controller on port 1 in enabled teleop.
The model starts on the bottom stop. View `Arm/Simulation` in Glass or AdvantageScope
and compare the fused and absolute angles, mode, current and limit switches in SmartDashboard.
The simulated switches operate exactly at the hard stops. Real travel, friction and impact
loads need bench verification. Run `./gradlew test --tests '*Arm*'` for the arm tests.
