# Routes (Pedro Pathing 3)

Describe autos as **legs**, exactly like `route-planner.html`; `Route` converts to Pedro.

## Frame
- Positions: **cm from the A1 corner**. +x toward blue (columns A..F), +y toward the far wall (rows 1..6). Field 365.75 cm, tile 60.96 cm.
- Headings: **degrees**, 0 = facing +x (blue), CCW positive: 90 = far wall, 180 = red wall, 270 = audience.
  (`FieldLocator` "facing" = heading - 90.)

## Leg parameters
| Planner leg | Code |
|---|---|
| Start x, y, facing | `Route.start(x, y, h)` |
| Line, same start/end facing | `.line(x, y, h)` |
| Line, turn h1 -> h2 (shortest way) | `.line(x, y, h1, h2)` |
| ... turn done by t | `.line(x, y, h1, h2, t)` |
| Line, face along path | `.lineFacingPath(x, y)` |
| Curve (control cx, cy) | `.curve(cx, cy, x, y, h)` / `(…, h1, h2)` / `(…, h1, h2, t)` |
| Curve, face along path | `.curveFacingPath(cx, cy, x, y)` |
| Stop and do something | `.then("name", Route.Action.once(() -> ...))`, `.waitSeconds(s)` |
| Other alliance | `route.rotatedForOtherAlliance()` (field rotated 180 deg) |

Each leg starts where the previous ended. Legs are chained into one smooth path; the runner
splits the chain at actions, and turns in place first when a leg starts facing differently than
the previous leg ended (same as the planner's "Turns in place").

## Running
```java
RouteRunner runner = new RouteRunner(this);
runner.init(route);   // INIT, robot still
waitForStart();
runner.run(route);
```
Don't call `robot.updateOdometry()` in a route OpMode (Pedro owns the Pinpoint).
See `RouteExampleAuto`.

## Tuning (once, and after big robot changes)
AutoTune web page: http://192.168.43.1:10158 (robot Wi-Fi). Procedures are in `Tuning.java`:
Already done (2026-12-19): pod type, pod directions and offsets were verified by pushing the robot
tile by tile with `detectortest`, and Pedro's drivetrain is turned 180 deg in `Constants` so its
forward is the robot's PHYSICAL front (RobotHardware's forward is the physical back).
1. Tests > Odometry Test: xPod Good, yPod Good, Heading Good. If BOTH pods say "Flipped", undo the
   drivetrain remap in `Constants` (don't flip the pods).
2. Foresight Tuner: paste the generated code into `Constants.foresightConfig()` and set `FORESIGHT_TUNED = true`.
3. Tests > Line / Curve / Hold.
