package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

import java.util.Locale;

/**
 * Driver TeleOp. All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left
 * cycle the STATE / COMMANDS / CONTROLLER / VISION views in both INIT and RUN.
 * <p>
 * Controls (gamepad 1):
 * <ul>
 *   <li>Left stick: drive / strafe. Right stick X: turn.</li>
 *   <li>R1 (hold): intake on.</li>
 *   <li>R2 (analog): nectar gate, CLOSED at rest to OPEN at full press.</li>
 *   <li>L2 (analog): pollen feeder, RESTING at rest to PRESSED at full press.</li>
 *   <li>Circle (press): toggle ramp STOWED / DEPLOYED.</li>
 *   <li>Home / PS / guide (press, INIT or RUN): switch alliance RED &lt;-&gt; BLUE. Starts RED.</li>
 *   <li>Square (press): hold still and look (0.5 s) for the current alliance's AprilTags. If one
 *       is seen, drive to the closest logged shooting spot (SHOT_SPOTS): los -> forward/back,
 *       brg -> turn, yaw -> strafe. If none is seen, do nothing and turn the status light RED
 *       (until Square/Home is pressed or an alliance tag comes into view). Any stick input or
 *       another Square press cancels.</li>
 *   <li>D-pad Up / Down (INIT only): nectar shooter speed setting +/- 0.5 RPM (see
 *       {@link RobotHardware#DEFAULT_NECTAR_SHOOTER_RPM}); used as the nectar shooter target
 *       once running.</li>
 * </ul>
 * Servo positions live in {@link RobotHardware}; other tuning values are declared as locals
 * right next to the code that uses them.
 */
@TeleOp(name = "MecanumStraferChassis", group = "Drive")
public class MecanumStraferChassis extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();

    // Speed multiplier (1.0 = 100% full speed capacity)
    private double maxDrivePower = 1.0;
    // Turn-only multiplier for the right stick (auto turns at ~0.3)
    private double maxTurnPower = 0.8;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        RobotTelemetry ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        CommandLog log = ui.commands();

        robot.closeNectarGate();
        robot.releasePollenFeeder();
        robot.initRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // Cycle the status light while waiting at INIT so it's obvious the light is wired
        // (purely cosmetic/diagnostic).
        double[] initCyclePositions = {
                0.0,
                0.2,
                RobotHardware.STATUS_LIGHT_RED,
                0.4,
                0.6,
                RobotHardware.STATUS_LIGHT_GREEN,
                0.8,
                1.0,
        };
        double initCycleSecondsPerColor = 0.5;
        ui.setHeader("Chassis INIT: cycling status light. Ready to drive!");
        ElapsedTime initColorTimer = new ElapsedTime();
        int initColorIndex = 0;

        // Alliance: Home (guide/PS) button toggles RED <-> BLUE in INIT and RUN.
        RobotVision.Alliance alliance = RobotVision.Alliance.RED;
        boolean lastHome = false;

        // D-pad Up/Down adjust the nectar shooter speed setting during INIT (motor is not run here).
        double nectarShooterSettingStep = 0.5;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        while (!isStarted() && !isStopRequested()) {
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;
            if (dpadUp && !lastDpadUp) {
                robot.adjustNectarShooterRPMSetting(nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Nectar shooter setting %.1f RPM",
                        robot.getNectarShooterRPMSetting()));
            }
            if (dpadDown && !lastDpadDown) {
                robot.adjustNectarShooterRPMSetting(-nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Nectar shooter setting %.1f RPM",
                        robot.getNectarShooterRPMSetting()));
            }
            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                alliance = otherAlliance(alliance);
                log.add("Alliance -> " + alliance);
            }
            lastHome = home;
            ui.setHeader("Chassis INIT | Team: %s (Home to switch)", alliance);

            if (initColorTimer.seconds() >= initCycleSecondsPerColor) {
                initColorIndex = (initColorIndex + 1) % initCyclePositions.length;
                initColorTimer.reset();
            }
            robot.setStatusLightColor(initCyclePositions[initColorIndex]);
            robot.closeNectarGate();
            robot.releasePollenFeeder();
            robot.stowRamp();

            vision.update();
            ui.update();
        }

        waitForStart();
        robot.setStatusLightWhite();
        ui.setHeader("Chassis RUNNING");

        // Edge-detection state for command logging (log transitions only, not every loop).
        boolean lastIntakeOn = false;
        boolean lastNectarOpening = false;
        boolean lastPollenPressing = false;
        boolean lastCircle = false;
        boolean rampDeployed = false;
        double lastLightPwm = RobotHardware.STATUS_LIGHT_WHITE;

        // --- Square: drive to the closest logged shooting spot (see SHOT_SPOTS) ---
        // Three proportional loops on the alliance tag group, matching the VISION view:
        //   los -> forward/back,  brg -> turn,  yaw -> strafe.
        // TODO(user): verify each sign on the field; flip any axis that moves AWAY from its target.
        double alignDriveSign = -1.0;   // too far (los > target) -> physical forward = driveMecanum backward
        double alignTurnSign = -1.0;    // positive driveMecanum turn = clockwise; target left needs CCW
        double alignStrafeSign = 1.0;   // untested guess
        double alignDriveKp = 0.012;    // power per cm of los error
        double alignTurnKp = 0.015;     // power per degree of bearing error
        double alignStrafeKp = 0.012;   // power per degree of yaw error
        double alignMinPower = 0.08;    // enough to overcome mecanum roller friction
        double alignMaxPower = 0.35;
        double alignLosToleranceCm = 3.0;
        double alignBrgToleranceDeg = 2.0;
        double alignYawToleranceDeg = 4.0; // yaw is the noisiest of the three
        int alignSettleLoops = 3;          // consecutive in-tolerance loops before finishing
        double alignTimeoutSeconds = 6.0;
        double alignLostSeconds = 1.0;     // give up if the tag is out of view / has no pose this long
        double alignCancelStick = 0.2;     // any stick past this cancels the search / align
        boolean aligning = false;
        boolean lastSquare = false;
        ShotSpot alignSpot = null;
        int alignSettledCount = 0;
        ElapsedTime alignTimer = new ElapsedTime();
        ElapsedTime alignLostTimer = new ElapsedTime();

        // --- Square, step 1: look (standing still) for the alliance's tags ---
        // A short window instead of a single frame, since detections can flicker frame to frame.
        double searchLookSeconds = 0.5;
        boolean searching = false;
        boolean searchSawOtherAlliance = false;
        // Set when the look finds no alliance tag: status light shows RED until the next
        // Square / Home press or until an alliance tag comes into view.
        boolean searchFailed = false;
        ElapsedTime searchTimer = new ElapsedTime();

        while (opModeIsActive()) {
            vision.update();

            // 0a. Home (guide/PS): switch alliance. Cancels any align in progress.
            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                alliance = otherAlliance(alliance);
                log.add("Alliance -> " + alliance);
                searchFailed = false;
                if (aligning || searching) {
                    aligning = false;
                    searching = false;
                    log.add("Align CANCELLED (alliance changed)");
                }
            }
            lastHome = home;

            // 0b. Square: look for the alliance's tags (robot holds still); as soon as one is
            // seen, drive to the closest logged shooting spot. Pressing again cancels.
            boolean square = gamepad1.square;
            if (square && !lastSquare) {
                searchFailed = false;
                if (aligning || searching) {
                    aligning = false;
                    searching = false;
                    log.add("Align CANCELLED (Square)");
                } else {
                    searching = true;
                    searchSawOtherAlliance = false;
                    searchTimer.reset();
                    log.add("Search: looking for " + alliance + " tag");
                }
            }
            lastSquare = square;

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxTurnPower;

            boolean driverInput = Math.abs(gamepad1.left_stick_x) > alignCancelStick
                    || Math.abs(gamepad1.left_stick_y) > alignCancelStick
                    || Math.abs(gamepad1.right_stick_x) > alignCancelStick;

            // Search: hold still and look for an alliance tag for searchLookSeconds; if none
            // shows up, do nothing and show RED.
            if (searching) {
                RobotVision.SeenCode seen = vision.getClosest(alliance);

                // Diagnostic: tags are in view but they belong to the other alliance.
                if (seen == null && !searchSawOtherAlliance
                        && vision.isAllianceSeen(otherAlliance(alliance))) {
                    searchSawOtherAlliance = true;
                    log.add("Search: saw " + otherAlliance(alliance) + " tag (ignored, team is "
                            + alliance + ")");
                }

                if (driverInput) {
                    searching = false;
                    log.add("Search CANCELLED (driver input)");
                } else if (seen != null) {
                    // Found it (pose may lag a frame or two; the align loop waits
                    // alignLostSeconds for it). Hand over to the drive-to-spot loops below.
                    searching = false;
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;
                    alignSpot = null; // picked once a pose is available (below)
                    aligning = true;
                    alignSettledCount = 0;
                    alignTimer.reset();
                    alignLostTimer.reset();
                    log.add("Found " + alliance + " tag: " + seen.name);
                } else if (searchTimer.seconds() >= searchLookSeconds) {
                    searching = false;
                    searchFailed = true;
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;
                    log.add("Search: no " + alliance + " tag in view");
                } else {
                    // Hold still while looking.
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;
                }
            }

            // While aligning, the vision loops own all three axes; any stick input cancels.
            if (aligning) {
                RobotVision.SeenCode target = vision.getClosest(alliance);
                if (driverInput) {
                    aligning = false;
                    log.add("Align CANCELLED (driver input)");
                } else if (alignTimer.seconds() > alignTimeoutSeconds) {
                    aligning = false;
                    log.add("Align TIMED OUT");
                } else if (target == null || !target.hasPose) {
                    // Hold still and wait for the tag to come back.
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;
                    if (alignLostTimer.seconds() > alignLostSeconds) {
                        aligning = false;
                        log.add("Align STOPPED (no " + alliance + " tag in view)");
                    }
                } else {
                    alignLostTimer.reset();
                    if (alignSpot == null) {
                        alignSpot = closestSpot(target);
                        log.add(String.format(Locale.US,
                                "Align -> %s (los %.1f brg %+.1f yaw %+.1f)",
                                alignSpot.tile, alignSpot.losCm, alignSpot.brgDeg,
                                alignSpot.yawDeg));
                    }
                    double losError = target.lineOfSightCm - alignSpot.losCm; // + = too far
                    double brgError = target.bearingDeg - alignSpot.brgDeg;
                    double yawError = target.yawDeg - alignSpot.yawDeg;
                    forward = alignDriveSign * pControl(losError, alignDriveKp,
                            alignMinPower, alignMaxPower, alignLosToleranceCm);
                    turn = alignTurnSign * pControl(brgError, alignTurnKp,
                            alignMinPower, alignMaxPower, alignBrgToleranceDeg);
                    strafe = alignStrafeSign * pControl(yawError, alignStrafeKp,
                            alignMinPower, alignMaxPower, alignYawToleranceDeg);

                    if (forward == 0.0 && turn == 0.0 && strafe == 0.0) {
                        if (++alignSettledCount >= alignSettleLoops) {
                            aligning = false;
                            log.add(String.format(Locale.US,
                                    "Align DONE at %s (los %+.1f brg %+.1f yaw %+.1f off)",
                                    alignSpot.tile, losError, brgError, yawError));
                        }
                    } else {
                        alignSettledCount = 0;
                    }
                }
            }
            robot.driveMecanum(forward, strafe, turn);
            String alignStatus = searching ? " | LOOKING FOR TAG"
                    : aligning ? " | ALIGNING -> " + (alignSpot != null ? alignSpot.tile : "...")
                    : searchFailed ? " | NO TAG FOUND"
                    : "";
            ui.setHeader("Chassis RUNNING | Team: %s%s", alliance, alignStatus);

            // 2. Intake: R1 held
            boolean intakeOn = gamepad1.right_bumper;
            if (intakeOn) {
                robot.startIntake();
            } else {
                robot.stopIntake();
            }
            if (intakeOn != lastIntakeOn) {
                log.add(intakeOn ? "Intake ON" : "Intake OFF");
                lastIntakeOn = intakeOn;
            }

            // Triggers below this are treated as released.
            double triggerDeadband = 0.05;

            // 3. Nectar gate: R2 analog, CLOSED at rest -> OPEN at full press
            boolean nectarOpening = gamepad1.right_trigger > triggerDeadband;
            if (nectarOpening) {
                robot.setNectarGateOpenFraction(gamepad1.right_trigger);
            } else {
                robot.closeNectarGate();
            }
            if (nectarOpening != lastNectarOpening) {
                log.add(nectarOpening ? "Nectar gate OPENING" : "Nectar gate CLOSED");
                lastNectarOpening = nectarOpening;
            }

            // 4. Pollen feeder: L2 analog, RESTING at rest -> PRESSED at full press
            boolean pollenPressing = gamepad1.left_trigger > triggerDeadband;
            if (pollenPressing) {
                robot.setPollenFeederPressFraction(gamepad1.left_trigger);
            } else {
                robot.releasePollenFeeder();
            }
            if (pollenPressing != lastPollenPressing) {
                log.add(pollenPressing ? "Pollen feeder PRESSING" : "Pollen feeder RELEASED");
                lastPollenPressing = pollenPressing;
            }

            // 5. Ramp: Circle toggles STOWED / DEPLOYED
            boolean circle = gamepad1.circle;
            if (circle && !lastCircle) {
                rampDeployed = !rampDeployed;
                log.add(rampDeployed ? "Ramp DEPLOYED" : "Ramp STOWED");
            }
            lastCircle = circle;
            if (rampDeployed) {
                robot.deployRamp();
            } else {
                robot.stowRamp();
            }

            robot.setTargetPollenShooterRPM(robot.getPollenShooterRPMSetting());
            robot.setTargetNectarShooterRPM(robot.getNectarShooterRPMSetting());

            // 6. Status light tracks the firing position (touching the hive wall).
            // A failed Square search overrides it with RED until an alliance tag is in view.
            if (searchFailed && vision.isAllianceSeen(alliance)) {
                searchFailed = false;
            }
            double lightPwm;
            String lightReason;
            if (searchFailed) {
                lightPwm = RobotHardware.STATUS_LIGHT_RED;
                lightReason = "Light RED (no " + alliance + " tag found)";
            } else if (vision.isAtFiringPosition()) {
                lightPwm = RobotHardware.STATUS_LIGHT_GREEN;
                lightReason = "Light GREEN (at firing position)";
            } else if (vision.isCalibrated() && vision.isHiveSeen()) {
                lightPwm = RobotHardware.STATUS_LIGHT_RED;
                lightReason = "Light RED (hive in view, not at firing position)";
            } else {
                lightPwm = RobotHardware.STATUS_LIGHT_WHITE;
                lightReason = "Light WHITE (no hive / not calibrated)";
            }
            if (lightPwm != lastLightPwm) {
                log.add(lightReason);
                lastLightPwm = lightPwm;
            }
            robot.setStatusLightColor(lightPwm);

            ui.update();
        }

        vision.close();
    }

    /** A logged shooting spot: the camera's view of the hive from a tile where shots scored. */
    private static final class ShotSpot {
        final String tile;
        final double losCm;
        final double brgDeg;
        final double yawDeg;

        ShotSpot(String tile, double losCm, double brgDeg, double yawDeg) {
            this.tile = tile;
            this.losCm = losCm;
            this.brgDeg = brgDeg;
            this.yawDeg = yawDeg;
        }
    }

    /**
     * Spots from hive_shot_log.md (Log 2, 2026-12-12), all 2/3 or better. Values are the VISION
     * view's los / brg / yaw at the moment of the shot, relative to the tag group in view (so the
     * tile names are just labels). Unsigned values on the sheet (yaw of D5/A6/B6/C6, brg of C6)
     * are assumed +. Keep in sync with hive_shot_log.md.
     */
    private static final ShotSpot[] SHOT_SPOTS = {
            new ShotSpot("B1",  90.9,  +7.2,  -7.8), // 3/4
            new ShotSpot("C1",  94.1, +14.4,  +7.9), // 4/4
            new ShotSpot("D1",  99.4,  +6.5, +16.7), // 4/4
            new ShotSpot("E1", 105.3,  +3.8, +24.1), // 3/4
            new ShotSpot("B2",  91.2, +11.0, -11.2), // 4/4
            new ShotSpot("D2",  79.1,  +8.1, +15.2), // 3/4
            new ShotSpot("E2",  98.1,  +9.9, +31.2), // 4/4
            new ShotSpot("B5",  88.4, +14.1, +27.3), // 4/4
            new ShotSpot("C5",  81.0, +13.1, +18.2), // 3/4
            new ShotSpot("D5",  94.4, +12.3, +11.8), // 3/4
            new ShotSpot("E5",  96.0,  +9.6, -15.0), // 2/3
            new ShotSpot("A6", 101.8,  -0.3, +14.8), // 3/4
            new ShotSpot("B6",  95.5, +11.6, +13.5), // 4/4
            new ShotSpot("C6",  91.0, +14.0,  +8.0), // 4/4
            new ShotSpot("D6",  96.4,  +3.8,  -9.8), // 4/4
            new ShotSpot("E6", 103.6,  +0.2, -15.2), // 3/4
    };

    /**
     * How many cm of los one degree of yaw is worth when picking the closest spot. los says how
     * far from the hive, yaw says which side of it - the two together locate the robot.
     */
    private static final double SPOT_CM_PER_YAW_DEG = 1.0;

    /** Closest logged spot to what the camera sees now, by los and yaw (bearing is just a turn). */
    private static ShotSpot closestSpot(RobotVision.SeenCode seen) {
        ShotSpot best = SHOT_SPOTS[0];
        double bestDist = Double.MAX_VALUE;
        for (ShotSpot spot : SHOT_SPOTS) {
            double dLos = seen.lineOfSightCm - spot.losCm;
            double dYaw = (seen.yawDeg - spot.yawDeg) * SPOT_CM_PER_YAW_DEG;
            double dist = Math.hypot(dLos, dYaw);
            if (dist < bestDist) {
                bestDist = dist;
                best = spot;
            }
        }
        return best;
    }

    /** Proportional output clipped to [min, max] power; 0 once |error| is within tolerance. */
    private static double pControl(double error, double kp, double minPower, double maxPower,
                                   double tolerance) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        double power = Math.max(minPower, Math.min(maxPower, Math.abs(error) * kp));
        return Math.signum(error) * power;
    }

    private static RobotVision.Alliance otherAlliance(RobotVision.Alliance alliance) {
        return alliance == RobotVision.Alliance.RED
                ? RobotVision.Alliance.BLUE
                : RobotVision.Alliance.RED;
    }
}
