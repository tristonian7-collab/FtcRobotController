## TeamCode Module

This module holds our team's robot controller code: a 4-motor Mecanum drivetrain, two closed-loop
flywheels (the pollen shooter and the nectar shooter), an intake/feeder group, an AprilTag webcam, and a status light. All OpModes
share one hardware class so device names, directions and setup stay identical everywhere.

### Shared hardware: `RobotHardware`

Create one instance per OpMode and call `robot.init(hardwareMap)` first. Config names:

| Device | Config name | Required? |
|---|---|---|
| Drive motors | `frontLeftDrive`, `frontRightDrive`, `backLeftDrive`, `backRightDrive` | Yes |
| Pollen shooter flywheel | `shooterMotor` | Yes |
| Nectar shooter flywheel | `nectarShooter` | Yes |
| Intake motor | `feederMotor` | Optional |
| Feeder gate servo (positional) | `feederServo` | Optional |
| Pollen feeder servo (positional) | `pollenFeederServo` | Optional |
| Status light (goBilda, servo port 1) | `statusLight` (mapped by `StatusLight`, owned by `RobotVision`) | Optional |
| IMU | `imu` | Optional |
| Odometry (goBILDA Pinpoint, I2C bus 1 port 3) | `odometry pod` | Optional (used by `detectortest`) |
| Webcam | `Webcam 1` (mapped by each vision OpMode, not `RobotHardware`) | Optional |

The pollen shooter is `pollenShooter` in code, but its config name is kept as `shooterMotor` for
Driver Station compatibility (no robot configuration changes needed).

Optional devices are left `null` when missing, so null-check them. `leftServo`/`rightServo` were
removed because they are no longer on the robot.

Key helpers: `driveMecanum(forward, strafe, turn)` (positive strafe = right, negative = left),
`stopDrive()`, `setIntakePower()`, `setFeederServoPosition()`, `setPollenFeederServoPosition()`,
`setTargetPollenShooterRPM()` / `getPollenShooterRPM()`.

### Status light (all OpModes)

`hardware/StatusLight.java` only knows how to show a color (`StatusLight.Color` enum with the
goBilda PWM positions). `RobotVision` owns it and sets it on every `vision.update()`. The colors
come from two places:

* INIT: the selected alliance color (RED or BLUE). Alliance can only be changed in INIT;
  `vision.start()` (called right after PLAY) locks it.
* RUN, in priority order:
  * Targeting statuses - decided by `targeting/ShotAligner` and pushed with
    `vision.setTargetingStatus(...)`. Only in OpModes that run a `ShotAligner` every loop.
    1. GREEN: in shooting position - at least 3 of our alliance group's 4 tags in view and los /
       brg / yaw all within tolerance (3 cm / 2 deg / 4 deg) of a logged spot in `ShotSpots`
       (with hysteresis and a short dropout hold). Shows with or without Square.
    2. ORANGE: `ShotAligner` is positioning (TeleOp Square held, or an Auto aligning before a shot).
  * Vision statuses - decided by `RobotVision` from what the camera sees:
    3. WHITE: a full 4-tag group of our alliance (SCORING or AUDIENCE) is in view.
    4. VIOLET (purple): only part (1-3 of 4 tags) of a group of our alliance is in view.
    5. RED: otherwise.

  Smoothing: in RUN a new color must hold for `RobotVision.LIGHT_DEBOUNCE_SECONDS` (0.25 s)
  before the light switches, so a tag dropping out for a frame doesn't flash it.

Targeting lives in the `targeting` package:

* `targeting/ShotSpots.java` - the logged shooting spots (from `targeting/hive_shot_log.md`) and
  their tolerances.
* `targeting/ShotAligner.java` - drives to the closest spot (los -> forward/back, brg -> turn,
  yaw -> strafe). All alignment tuning (signs, gains, power limits, dropout hold) lives here.
  TeleOp Square calls `update()` every loop; Auto calls `alignBlocking(opMode, timeout, tick)`
  (`primaryshooterautoone` aligns before each shot).

Pollen shooter speed is closed-loop (RPM via `DcMotorEx` velocity). The only pollen shooter API is
RPM; the old power-based API is gone. The shared default is
`RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM` (25.5), the single setting used by every OpMode (TeleOp
and all Autos). It can be edited live from Panels (see below).

`RobotHardware` is `@Configurable` (Panels, http://192.168.43.1:8001, Configurables widget):
every non-final static (servo positions, drive calibration, shooter speeds and PIDF) can be edited
live. Edits are lost on app restart; paste final values back into `RobotHardware`.

Shooter velocity PIDF gains live in `RobotHardware.NECTAR_P/I/D/F` / `POLLEN_P/I/D/F` (plain
doubles so Panels lists them) and are applied by `RobotHardware.init()` for every OpMode. With
`SEED_SHOOTER_PIDF_FROM_MOTOR = true` the first `init()` copies the motor controller's firmware
defaults in so Panels can show them (refresh the page); set it to false once tuned values are pasted.
`MecanumStraferChassis` calls `robot.applyShooterPidfIfChanged()` every loop, so gain edits take
effect immediately: tune by running the TeleOp with the Panels Graph widget plotting
NectarTarget/NectarActual and PollenTarget/PollenActual. Paste the final values into those fields.

The team's own Panels plugin lives in `telemetry/dashboard/` (switch: `LaptopDashboard.ENABLED`;
web sources in `TeamCode/src/main/dashboard-web/`, gzipped into the APK by the `gzipDashboardWeb`
Gradle task). In Panels add widgets from "Team Dashboard":
* State / Vision / Odometer / Controller / Commands - live copies of the Driver Hub views from any
  OpMode that uses `RobotTelemetry` (all of them at once, whatever the Driver Hub shows).
* Route Planner - the route-planner.html editor plus the live robot pose. Run the OpMode
  "Dashboard: Route Player" (INIT, then START), then press "Play on robot": the robot drives in a
  straight line to the route start, then runs the legs (speed cap slider, Stop button). Needs
  Foresight tuned (`pedro/Constants.FORESIGHT_TUNED`); before that it only shows the live pose.

Servo angles assume a 300 degree full range (`*_FULL_RANGE_DEGREES`), which is still an
uncalibrated TODO. If a servo moves the wrong way, flip its direction in `RobotHardware.init`.

`hardware/TestHardware.java` is a parallel copy of the hardware class for experiments.

### OpModes

| OpMode (Driver Station name) | Class | Type | What it does |
|---|---|---|---|
| MecanumStraferChassis | `MecanumStraferChassis` | TeleOp | Main driving OpMode (controls below). |
| primaryshooterauto | `PrimaryShooterAuto` | Auto | Feeder/gate shooting sequence; wheels currently disabled for testing. |
| secondaryparking | `SecondaryParking` | Auto | (Replaces `secondaryred` and `secondaryblue`.) Alliance is picked in INIT: starts RED, Home switches RED <-> BLUE, shown on the status light, locked at PLAY. Spins up the pollen shooter and watches for an AprilTag of that alliance (red 30-37 / blue 38-45; the other alliance's tags are ignored) for up to 10 s. If one is seen it fires (about 3 s), then always parks: 60 cm backward, then 180 cm left, then a final 30 cm to the real-right. Same path for both alliances. The intake runs for the whole run. |
| AprilTag Auto Firing | `AprilTagAutonomous` | Auto | Tracks an AprilTag and fires. |
| AprilTag Light Detector | `AprilTagLightDetector` | TeleOp | Vision diagnostic. |
| AprilTag Distance Test | `DistanceTest` | TeleOp | Reads tag range for calibration. |
| Status Light Test | `StatusLightTest` | TeleOp | Cycles the status light to verify wiring and config. |
| EncoderTest | `EncoderTest` | TeleOp | Runs the pollen shooter at the default RPM and shows revs and RPM. |

`CornerAuto` ("secondaryparking2", a 60 cm strafe-only auto) was removed.

### TeleOp controls (gamepad 1, `MecanumStraferChassis`)

* Left stick: drive and strafe. Right stick X: turn.
* R1 (hold): intake on.
* R2 (analog): nectar gate, closed at rest to open at full press.
* L2 (analog): pollen feeder, resting at rest to pressed at full press.
* Circle (press): toggle the ramp stowed / deployed.
* Home / PS button (press, INIT only): switch alliance RED <-> BLUE (starts RED). Shown in the
  header line and on the status light. Locked once PLAY is pressed. The primary autos and
  `secondaryparking` use the same Home toggle.
* Square (hold): position. While held and a full 4-tag group of our alliance (red 30-37,
  blue 38-45) is in view, drive to the closest logged shooting spot (`ShotAligner`, picked once per
  hold). los drives forward/back, brg turns, yaw strafes; each axis stops inside its tolerance
  (3 cm / 2 deg / 4 deg). Sticks are ignored while positioning. Let go to stop. If no full group
  is in view, the sticks drive as normal.
* The pollen shooter runs continuously at the pollen shooter setting (starts at
  `DEFAULT_POLLEN_SHOOTER_RPM`). STATE telemetry shows `PollenShooter(Config/Target/Actual)`, all in
  the same unit as `DEFAULT_POLLEN_SHOOTER_RPM`.
* The nectar shooter is closed loop (encoder velocity control) and runs continuously at its own
  RPM setting (starts at `DEFAULT_NECTAR_SHOOTER_RPM`). During INIT, D-pad Up/Down change that
  setting by 0.5 RPM.
* Status light: see "Status light (all OpModes)" above.

### Autonomous conventions

* Movement is time-based: distance divided by `CM_PER_SECOND` (71.33) at `DRIVE_SPEED` 0.5, with 500 ms ramp-up and ramp-down. There is no encoder feedback.
* AprilTag range is corrected with `DISTANCE_CALIBRATION_SCALE` = (160/145) * 1.02.
* Vision setup is wrapped in try/catch, so OpModes still run if the webcam is missing.

### Git

Branch is `master`; remote is `tristonian7-collab/FtcRobotController`. On Windows, git may not be on
the PATH inside Android Studio's terminal. Use `C:\Program Files\Git\cmd\git.exe`. Pushes
authenticate through Git Credential Manager (the "Connect to GitHub" window).

---

## Adding OpModes (general FTC guidance)

The process for adding OpModes is straightforward.

## Creating your own OpModes

The easiest way to create your own OpMode is to copy a Sample OpMode and make it your own.

Sample opmodes exist in the FtcRobotController module.
To locate these samples, find the FtcRobotController module in the "Project/Android" tab.

Expand the following tree elements:
 FtcRobotController/java/org.firstinspires.ftc.robotcontroller/external/samples

### Naming of Samples

To gain a better understanding of how the samples are organized, and how to interpret the
naming system, it will help to understand the conventions that were used during their creation.

These conventions are described (in detail) in the sample_conventions.md file in this folder.

To summarize: A range of different samples classes will reside in the java/external/samples.
The class names will follow a naming convention which indicates the purpose of each class.
The prefix of the name will be one of the following:

Basic:  	This is a minimally functional OpMode used to illustrate the skeleton/structure
            of a particular style of OpMode.  These are bare bones examples.

Sensor:    	This is a Sample OpMode that shows how to use a specific sensor.
            It is not intended to drive a functioning robot, it is simply showing the minimal code
            required to read and display the sensor values.

Robot:	    This is a Sample OpMode that assumes a simple two-motor (differential) drive base.
            It may be used to provide a common baseline driving OpMode, or
            to demonstrate how a particular sensor or concept can be used to navigate.

Concept:	This is a sample OpMode that illustrates performing a specific function or concept.
            These may be complex, but their operation should be explained clearly in the comments,
            or the comments should reference an external doc, guide or tutorial.
            Each OpMode should try to only demonstrate a single concept so they are easy to
            locate based on their name.  These OpModes may not produce a drivable robot.

After the prefix, other conventions will apply:

* Sensor class names are constructed as:    Sensor - Company - Type
* Robot class names are constructed as:     Robot - Mode - Action - OpModetype
* Concept class names are constructed as:   Concept - Topic - OpModetype

Once you are familiar with the range of samples available, you can choose one to be the
basis for your own robot.  In all cases, the desired sample(s) needs to be copied into
your TeamCode module to be used.

This is done inside Android Studio directly, using the following steps:

 1) Locate the desired sample class in the Project/Android tree.

 2) Right click on the sample class and select "Copy"

 3) Expand the  TeamCode/java folder

 4) Right click on the org.firstinspires.ftc.teamcode folder and select "Paste"

 5) You will be prompted for a class name for the copy.
    Choose something meaningful based on the purpose of this class.
    Start with a capital letter, and remember that there may be more similar classes later.

Once your copy has been created, you should prepare it for use on your robot.
This is done by adjusting the OpMode's name, and enabling it to be displayed on the
Driver Station's OpMode list.

Each OpMode sample class begins with several lines of code like the ones shown below:

```
 @TeleOp(name="Template: Linear OpMode", group="Linear Opmode")
 @Disabled
```

The name that will appear on the driver station's "opmode list" is defined by the code:
 ``name="Template: Linear OpMode"``
You can change what appears between the quotes to better describe your opmode.
The "group=" portion of the code can be used to help organize your list of OpModes.

As shown, the current OpMode will NOT appear on the driver station's OpMode list because of the
  ``@Disabled`` annotation which has been included.
This line can simply be deleted , or commented out, to make the OpMode visible.



## ADVANCED Multi-Team App management:  Cloning the TeamCode Module

In some situations, you have multiple teams in your club and you want them to all share
a common code organization, with each being able to *see* the others code but each having
their own team module with their own code that they maintain themselves.

In this situation, you might wish to clone the TeamCode module, once for each of these teams.
Each of the clones would then appear along side each other in the Android Studio module list,
together with the FtcRobotController module (and the original TeamCode module).

Selective Team phones can then be programmed by selecting the desired Module from the pulldown list
prior to clicking to the green Run arrow.

Warning:  This is not for the inexperienced Software developer.
You will need to be comfortable with File manipulations and managing Android Studio Modules.
These changes are performed OUTSIDE of Android Studios, so close Android Studios before you do this.
 
Also.. Make a full project backup before you start this :)

To clone TeamCode, do the following:

Note: Some names start with "Team" and others start with "team".  This is intentional.

1)  Using your operating system file management tools, copy the whole "TeamCode"
    folder to a sibling folder with a corresponding new name, eg: "Team0417".

2)  In the new Team0417 folder, delete the TeamCode.iml file.

3)  the new Team0417 folder, rename the "src/main/java/org/firstinspires/ftc/teamcode" folder
    to a matching name with a lowercase 'team' eg:  "team0417".

4)  In the new Team0417/src/main folder, edit the "AndroidManifest.xml" file, change the line that contains
         package="org.firstinspires.ftc.teamcode"
    to be
         package="org.firstinspires.ftc.team0417"

5)  Add:    include ':Team0417' to the "/settings.gradle" file.
    
6)  Open up Android Studios and clean out any old files by using the menu to "Build/Clean Project""