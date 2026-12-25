# Optional LaserCAN alignment

Use the existing constructors for field poses with no suitable surface. The A and B buttons still use pose-only control. All three commands also accept a final `LaserAlignmentConfig` argument. A single command owns the drivetrain during both phases. LaserCAN remains an independent, read-only sensor input.

## Try it in WPILib simulation

1. Start **WPILib: Simulate Robot Code**, select the simulator GUI, and enable Teleop. The repository maps Keyboard 0 to joystick port 0. Focus the simulator window for keyboard input.
2. Tap **Y** on an Xbox controller (**V** on Keyboard 0). This resets the simulated robot to (2.0, 4.2) facing tag 20 at (4, 4). Starting from the field origin can exceed the five-second command deadline.
3. Hold **X** (**C** on Keyboard 0). Watch `LaserCAN/Sim/Phase` progress through `APPROACH`, `PRECISION`, and `SETTLING`. Look for `LaserCAN/Sim/Result` to reach `SUCCESS`. Release X before repeating. A and B are unchanged.
4. Compare `LaserCAN/Sim/TrueGapMeters` (instantaneous beam distance) with `LaserCAN/DistanceMeters` (delayed, noisy sensor reading). The target gap is 0.15 m. The robot center should finish near (3.522, 4.00), heading 0 degrees.

X and Y are simulation-only. The practice layout puts tag 20 at X = 4.000 m. The simulated Blue Hub face is at X = 4.022 m. The robot stops 0.35 m (sensor mount) + 0.15 m (gap) short of the **wall**, so its final X is 4.022 − 0.50 = 3.522 m.

### Try a wall without an AprilTag

Set `LaserCAN/Sim/SideWall` to true, tap **Y**, then hold **X**. The robot starts at (8, 2) facing −90° toward the perimeter at Y = 0. This time `DriveToPose` uses the field pose to steer and the LaserCAN to set the final gap. Expect the robot center near (8, 0.50) with a 0.15 m reading. Set the switch back to false and tap **Y** to return to the Hub.

### How the simulated beam works

`FieldWalls.java` draws three rectangles using approximate dimensions from WPILib's 2026 welded field. The perimeter and two Hubs give 12 wall segments. To add another surface, add a `new Wall(x1, y1, x2, y2)` to the list with both endpoints in meters.

`Wall.distanceFrom()` views each segment from the sensor, where the beam points along positive X. It checks where the segment crosses Y = 0. `LaserCanSimulation` takes the closest hit in front of the sensor using the drivetrain's ground truth pose. A miss or a hit beyond sensor range gives an invalid reading. The simulation models distance only, without collision physics or CAN bus traffic.

### Check handoff speed in AdvantageScope

Plot the `vx` field of `/DriveState/Speeds` alongside `/SmartDashboard/LaserCAN/Sim/Phase` and `/SmartDashboard/LaserCAN/DistanceMeters` in the live NetworkTables data. The speed is robot-relative. For the Hub, the Y reset points the robot along field +X, so forward speed should track the slope of field X in this test. The dashboard publishes the phase on the next scheduler cycle. With a valid surface, look for continuous forward motion as `APPROACH` changes to `PRECISION`, followed by braking at the final gap.

### SmartDashboard experiments

Change these entries under `LaserCAN/Sim/`. Only `SideWall` requires a Y reset.

| Entry | Default | Effect |
| --- | ---: | --- |
| `SideWall` | false | Select the untagged perimeter approach on the next Y reset. |
| `WallOffsetMeters` | 0 | Positive values expand the Hubs and shrink the perimeter by moving each face into the driving area. Goals stay fixed. |
| `Disconnected` | false | Immediately clears queued samples and invalidates the reading. |
| `NoiseMm` | 2 | Uniform noise of up to ±2 mm before rounding to whole millimeters. |
| `PeriodMs` | 33 | Nominal time between sensor captures. A reading expires 100 ms after delivery. |
| `LatencyMs` | 33 | Delivery delay, bounded to 0–1000 ms. Capture and delivery occur on scheduler ticks. |
| `MaxRangeMeters` | 1.3 | Farthest valid return. |
| `DropoutPercent` | 0 | Chance of an invalid return on each capture, from 0 to 100. |

- With `SideWall` false, set `WallOffsetMeters` to `0.04`, tap Y, and hold X. The center should stop near X = 3.482 m while keeping a 0.15 m gap. A discrepancy above 0.10 m can prevent handoff.
- Set `Disconnected` true before starting. Expect `LASER_UNAVAILABLE` at the handoff point. Toggle it during `PRECISION` to test `LASER_LOST`. Both outcomes stop the command.
- Restore the defaults before repeating the nominal run. Y resets the pose and clears queued frames, preserving dashboard settings.

## Hardware configuration example

Verify the measurements against the robot before enabling motion. The following example uses a different tag standoff from the simulator. Use a free button or replace the simulation binding when adapting this example.

```java
var alignment = new LaserAlignmentConfig(
    laserCan,  // existing LaserCanSubsystem
    0.15,      // desired gap from sensor face to surface, meters
    0.40,      // handoff distance before the final robot-center pose, meters
    0.005,     // gap tolerance, meters
    0.25);     // maximum requested precision speed, m/s

joystick.x().whileTrue(new DriveToTag(drivetrain, 20, 1.0, alignment));
```

You can also use `new DriveToPose(drivetrain, goalPose, alignment)` or
`new DriveToVisibleTag(drivetrain, vision, distanceMeters, alignment)`.

The sensor must face forward toward a continuous flat surface normal to the goal heading. At the final field pose the sensor should read 0.15 m in this example. A 1 m tag standoff would require the sensor face plus any offset between the surface and the tag to account for the other 0.85 m. Measure the actual geometry. Verify the beam stays on the surface during lateral corrections. These commands assume a clear path.

## Approach and handoff

- The pose controller aims 0.40 m short of the final pose in this example. Starting inside the handoff distance preserves the starting forward position during acquisition.
- The 100 ms LaserCAN check runs while the robot decelerates. The approach targets 95% of the speed limit for handoff (0.2375 m/s with the default settings), allowing 0.20 s for the drivetrain to slow down before the handoff region. Once the readings qualify, the robot can transfer while moving. Measured speed must be at or below the smaller of 0.5 m/s and the configured precision speed.
- If the readings fail validation before transfer, the robot brakes at the staging point and waits for a new 100 ms window. The one-second acquisition timeout still starts only once the robot is slow and aligned in the handoff region.
- Handoff requires a slow, aligned approach, lateral error at most 10 cm, heading error at most 5 degrees, and a valid gap within 10 cm of the pose prediction for 100 ms. At the handoff point the example gap is 0.55 m. A disagreement, missing surface or stale measurement cannot authorize placement.
- In precision mode the laser controls forward motion, odometry and vision control lateral motion, and the heading controller stays active. The same velocity limiters operate across the transition. Losing a plausible measurement stops the command immediately.
- On hardware, check `LaserCAN/Fresh` and `LaserCAN/DistanceMeters` with the drivetrain disabled first. The frame monitor checks arrivals on the roboRIO bus against a 100 ms limit because Grapple can cache measurements for 500 ms. Verify the freshness flag drops when the sensor is unplugged. Simulation supplies distances through Grapple's `MockLaserCan`.

## Completion

Use `getPhase()` for progress and `getResult()` for the outcome. Only `SUCCESS` sets `isAligned()` true. The result stays latched after the command releases the drivetrain. There is no active position hold.

Both modes require 150 ms of continuous alignment with speed below 0.10 m/s and rotation below 5 degrees/s. Pose-only tolerance is 2.54 cm. Laser mode uses the configured gap tolerance and 1.5 cm lateral tolerance. Both require the heading profile to finish within 1 degree.

The overall limit is 5 seconds from scheduling, including acquisition and settling. Acquisition times out after 1 second in the handoff region. The 1 second settling deadline starts on first entry near the goal with heading within 5 degrees. The pose-only region is 10 cm and the laser region uses five times each final translation tolerance. Leaving tolerance restarts the success debounce only.

`NO_TARGET`, `TIMEOUT`, `SETTLE_TIMEOUT`, `LASER_UNAVAILABLE`, `LASER_LOST`, and `INTERRUPTED` are unsuccessful. Gate subsequent actions explicitly.

```java
var align = new DriveToPose(drivetrain, goalPose, alignment);
return Commands.sequence(align, Commands.either(placePiece, abortScoring, align::isAligned));
```
