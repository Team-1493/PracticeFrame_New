# Optional LaserCAN alignment

Use the existing constructors for field poses with no suitable surface. The A and B buttons still use pose-only control. All three commands also accept a final `LaserAlignmentConfig` argument. A single command owns the drivetrain during both phases. LaserCAN remains an independent, read-only sensor input.

## Example

The measurements below are examples. Verify them against the robot before enabling motion. In `RobotContainer.configureBindings()`, with the corresponding command imports, you could bind a test approach like this.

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
- Handoff requires a slow, aligned approach, lateral error at most 10 cm, heading error at most 5 degrees, and a valid gap within 10 cm of the pose prediction for 100 ms. At the handoff point the example gap is 0.55 m. A disagreement, missing surface or stale measurement cannot authorize placement.
- In precision mode the laser controls forward motion, odometry and vision control lateral motion, and the heading controller stays active. The same velocity limiters operate across the transition. Losing a plausible measurement stops the command immediately.
- On hardware, check `LaserCAN/Fresh` and `LaserCAN/DistanceMeters` with the drivetrain disabled first. The frame monitor checks arrivals on the roboRIO bus against a 100 ms limit because Grapple can cache measurements for 500 ms. Verify the freshness flag drops when the sensor is unplugged. Simulation uses a mock and requires supplied distances.

## Completion

Use `getPhase()` for progress and `getResult()` for the outcome. Only `SUCCESS` sets `isAligned()` true. This is a latched result, not an active position hold. A command that ends releases the drivetrain.

Both modes require 150 ms of continuous alignment with speed below 0.10 m/s and rotation below 5 degrees/s. Pose-only tolerance is 2.54 cm. Laser mode uses the configured gap tolerance and 1.5 cm lateral tolerance. Both require the heading profile to finish within 1 degree.

The overall limit is 5 seconds from scheduling, including acquisition and settling. Acquisition times out after 1 second in the handoff region. The 1 second settling deadline starts on first entry near the goal with heading within 5 degrees. The pose-only region is 10 cm and the laser region uses five times each final translation tolerance. Leaving tolerance restarts the success debounce only.

`NO_TARGET`, `TIMEOUT`, `SETTLE_TIMEOUT`, `LASER_UNAVAILABLE`, `LASER_LOST`, and `INTERRUPTED` are unsuccessful. Gate subsequent actions explicitly.

```java
var align = new DriveToPose(drivetrain, goalPose, alignment);
return Commands.sequence(align, Commands.either(placePiece, abortScoring, align::isAligned));
```
