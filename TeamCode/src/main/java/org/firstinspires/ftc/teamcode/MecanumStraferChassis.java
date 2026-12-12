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
 *   <li>Square (press): auto-turn so the shooter points at the current alliance's AprilTags.
 *       Left stick still drives/strafes while aligning. Stops when aligned, when the tag is lost,
 *       on timeout, if the right stick is moved, or if Square is pressed again.</li>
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

        // --- Square: auto-align the shooter with the current alliance's AprilTags ---
        // Proportional turn on the camera bearing to the tag group (bearing > 0 = target is left).
        double alignKp = 0.015;            // turn power per degree of error
        double alignMinPower = 0.08;       // enough to overcome mecanum roller friction
        double alignMaxPower = 0.35;
        double alignToleranceDeg = 2.0;    // "aligned" when |error| is within this
        int alignSettleLoops = 3;          // consecutive in-tolerance loops before finishing
        double alignBearingOffsetDeg = 0.0; // TODO(user): set if the camera isn't centred on the shooter
        // TODO(user): flip to +1.0 if the robot turns AWAY from the tag.
        double alignTurnSign = -1.0;       // positive driveMecanum turn = clockwise; target left needs CCW
        double alignTimeoutSeconds = 3.0;
        double alignLostSeconds = 0.5;     // give up if the tag is out of view this long
        double alignCancelStick = 0.2;     // right stick past this cancels the align
        boolean aligning = false;
        boolean lastSquare = false;
        int alignSettledCount = 0;
        ElapsedTime alignTimer = new ElapsedTime();
        ElapsedTime alignLostTimer = new ElapsedTime();

        while (opModeIsActive()) {
            vision.update();

            // 0a. Home (guide/PS): switch alliance. Cancels any align in progress.
            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                alliance = otherAlliance(alliance);
                log.add("Alliance -> " + alliance);
                if (aligning) {
                    aligning = false;
                    log.add("Align CANCELLED (alliance changed)");
                }
            }
            lastHome = home;

            // 0b. Square: start (or cancel) auto-align.
            boolean square = gamepad1.square;
            if (square && !lastSquare) {
                if (aligning) {
                    aligning = false;
                    log.add("Align CANCELLED (Square)");
                } else {
                    aligning = true;
                    alignSettledCount = 0;
                    alignTimer.reset();
                    alignLostTimer.reset();
                    log.add("Align to " + alliance + " tag START");
                }
            }
            lastSquare = square;

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxTurnPower;

            // While aligning, the vision loop owns the turn; the driver can still drive/strafe.
            if (aligning) {
                RobotVision.SeenCode target = vision.getClosest(alliance);
                if (Math.abs(gamepad1.right_stick_x) > alignCancelStick) {
                    aligning = false;
                    log.add("Align CANCELLED (driver turned)");
                } else if (alignTimer.seconds() > alignTimeoutSeconds) {
                    aligning = false;
                    log.add("Align TIMED OUT");
                } else if (target == null || !target.hasPose) {
                    turn = 0.0; // hold still and wait for the tag to come back
                    if (alignLostTimer.seconds() > alignLostSeconds) {
                        aligning = false;
                        log.add("Align STOPPED (no " + alliance + " tag in view)");
                    }
                } else {
                    alignLostTimer.reset();
                    double error = target.bearingDeg - alignBearingOffsetDeg;
                    if (Math.abs(error) <= alignToleranceDeg) {
                        turn = 0.0;
                        if (++alignSettledCount >= alignSettleLoops) {
                            aligning = false;
                            log.add(String.format(Locale.US, "Align DONE (%.1f deg off)", error));
                        }
                    } else {
                        alignSettledCount = 0;
                        double power = Math.max(alignMinPower,
                                Math.min(alignMaxPower, Math.abs(error) * alignKp));
                        turn = alignTurnSign * Math.signum(error) * power;
                    }
                }
            }
            robot.driveMecanum(forward, strafe, turn);
            ui.setHeader("Chassis RUNNING | Team: %s%s", alliance, aligning ? " | ALIGNING" : "");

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
            double lightPwm;
            String lightReason;
            if (vision.isAtFiringPosition()) {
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

    private static RobotVision.Alliance otherAlliance(RobotVision.Alliance alliance) {
        return alliance == RobotVision.Alliance.RED
                ? RobotVision.Alliance.BLUE
                : RobotVision.Alliance.RED;
    }
}
