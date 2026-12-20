package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.targeting.ShotAligner;
import org.firstinspires.ftc.teamcode.targeting.ShotSpots;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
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
 *   <li>X / Cross (press): toggle flower servo 0 &lt;-&gt; 110 degrees. While open, the nectar
 *       shooter runs at the flower-open nectar speed (default
 *       {@link RobotHardware#DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM}); the pollen shooter speed
 *       does not change.</li>
 *   <li>Home / PS / guide (press, INIT only): switch alliance RED &lt;-&gt; BLUE. Starts RED.
 *       Locked once PLAY is pressed.</li>
 *   <li>Square (hold): position. While held and a full 4-tag group of our alliance is in view,
 *       drive to the closest logged shooting spot ({@link ShotSpots}, via {@link ShotAligner}): los -> forward/back,
 *       brg -> turn, yaw -> strafe. Sticks are ignored while positioning. Let go to stop. If no
 *       full group is in view, the sticks drive as normal. Once positioning has started it
 *       keeps going on 3 of 4 tags, and rides through short detection dropouts (motion blur)
 *       using the last good target.</li>
 *   <li>D-pad Up / Down (INIT only): flower-open nectar shooter speed +/- 0.5 RPM. The normal
 *       nectar speed is always {@link RobotHardware#DEFAULT_NECTAR_SHOOTER_RPM}.</li>
 * </ul>
 * The status light is driven entirely by {@link RobotVision}; this OpMode only tells it the
 * alliance (INIT) and when PLAY is pressed. The targeting colors (GREEN in position, ORANGE
 * positioning) come from {@link ShotAligner}.
 * <p>
 * Servo positions live in {@link RobotHardware}; other tuning values are declared as locals
 * right next to the code that uses them.
 */
@TeleOp(name = "MecanumStraferChassis", group = "Drive")
public class MecanumStraferChassis extends LinearOpMode {

    protected final RobotHardware robot = new RobotHardware();
    protected final RobotVision vision = new RobotVision();

    // Speed multiplier (1.0 = 100% full speed capacity)
    private double maxDrivePower = 1.0;
    // Turn-only multiplier for the right stick (auto turns at ~0.3)
    private double maxTurnPower = 0.8;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        RobotTelemetry ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        CommandView log = ui.commands();
        onUiReady(ui);

        robot.closeNectarGate();
        robot.releasePollenFeeder();
        robot.initRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // Alliance: Home (guide/PS) toggles RED <-> BLUE, INIT only. The status light shows it.
        boolean lastHome = false;

        // D-pad Up/Down adjust the FLOWER-OPEN nectar shooter speed during INIT (motor is not run
        // here). The normal nectar speed always stays at DEFAULT_NECTAR_SHOOTER_RPM.
        double nectarShooterSettingStep = 0.5;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        while (!isStarted() && !isStopRequested()) {
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;
            if (dpadUp && !lastDpadUp) {
                robot.adjustFlowerOpenNectarShooterRPMSetting(nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Flower-open nectar speed %.1f RPM",
                        robot.getFlowerOpenNectarShooterRPMSetting()));
            }
            if (dpadDown && !lastDpadDown) {
                robot.adjustFlowerOpenNectarShooterRPMSetting(-nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Flower-open nectar speed %.1f RPM",
                        robot.getFlowerOpenNectarShooterRPMSetting()));
            }
            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                vision.toggleAlliance();
                log.add("Alliance -> " + vision.getAlliance());
            }
            lastHome = home;
            robot.closeNectarGate();
            robot.releasePollenFeeder();
            robot.stowRamp();

            vision.update();
            onVisionUpdated();
            ui.setHeader("Chassis INIT | Team: %s (Home to switch)%s", vision.getAlliance(),
                    headerExtra());
            ui.update();
        }

        waitForStart();
        vision.start(); // locks the alliance; light switches to the RUN rules
        log.add("Alliance locked: " + vision.getAlliance());

        // Edge-detection state for command logging (log transitions only, not every loop).
        boolean lastIntakeOn = false;
        boolean lastNectarOpening = false;
        boolean lastPollenPressing = false;
        boolean lastCircle = false;
        boolean rampDeployed = false;
        boolean lastCross = false;
        boolean flowerOpen = false;

        // --- Square (hold): drive to the closest logged shooting spot ---
        // All targeting logic, tuning and the GREEN / ORANGE light live in ShotAligner (shared
        // with Auto). aligner.update() must run every loop so GREEN works without Square too.
        ShotAligner aligner = new ShotAligner(robot, vision);
        boolean lastPositioning = false;
        ShotSpots.Spot loggedSpot = null; // last spot written to the command log

        while (opModeIsActive()) {
            vision.update();
            onVisionUpdated();

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxTurnPower;

            // 1b. Square held: position on the full alliance group (overrides the sticks).
            boolean squareHeld = gamepad1.square;
            // Not held: clears the alignment so the next hold picks a fresh spot.
            boolean positioning = aligner.update(squareHeld);
            ShotSpots.Spot alignSpot = aligner.getSpot();
            if (alignSpot != null && alignSpot != loggedSpot) {
                log.add(String.format(Locale.US,
                        "Positioning -> %s (los %.1f brg %+.1f yaw %+.1f)",
                        alignSpot.tile, alignSpot.losCm, alignSpot.brgDeg, alignSpot.yawDeg));
            }
            loggedSpot = alignSpot;
            if (positioning) {
                forward = aligner.getForward();
                strafe = aligner.getStrafe();
                turn = aligner.getTurn();
            }
            if (positioning != lastPositioning) {
                log.add(positioning ? "Positioning ON"
                        : squareHeld ? "Positioning PAUSED (no full " + vision.getAlliance() + " group)"
                        : "Positioning OFF");
                lastPositioning = positioning;
            }
            robot.driveMecanum(forward, strafe, turn);

            String status = aligner.isInShootingPosition()
                    ? " | IN POSITION " + aligner.getShootingSpot().tile
                    : positioning ? " | POSITIONING -> " + alignSpot.tile
                    : squareHeld ? " | NO FULL GROUP"
                    : "";
            ui.setHeader("Chassis RUNNING | Team: %s%s%s", vision.getAlliance(), status, headerExtra());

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

            // 6. Flower servo: X (cross) toggles 0 <-> 110 degrees
            boolean cross = gamepad1.cross;
            if (cross && !lastCross) {
                flowerOpen = !flowerOpen;
                log.add(flowerOpen ? "Flower servo 110 deg" : "Flower servo 0 deg");
            }
            lastCross = cross;
            if (flowerOpen) {
                robot.openFlower();
            } else {
                robot.closeFlower();
            }

            // 7. Shooters: pollen always at its setting; nectar switches to the flower-open speed
            //    while the flower is open. Shooter PIDF edited live in Panels (RobotHardware
            //    group) is pushed to the motors here; no-op unless a gain changed.
            if (robot.applyShooterPidfIfChanged()) {
                PIDFCoefficients n = RobotHardware.NECTAR_SHOOTER_PIDF;
                PIDFCoefficients p = RobotHardware.POLLEN_SHOOTER_PIDF;
                if (n != null) {
                    log.add(String.format(Locale.US, "Nectar PIDF %.3f %.3f %.3f %.3f", n.p, n.i, n.d, n.f));
                }
                if (p != null) {
                    log.add(String.format(Locale.US, "Pollen PIDF %.3f %.3f %.3f %.3f", p.p, p.i, p.d, p.f));
                }
            }
            robot.setTargetPollenShooterRPM(robot.getPollenShooterRPMSetting());
            robot.setTargetNectarShooterRPM(flowerOpen
                    ? robot.getFlowerOpenNectarShooterRPMSetting()
                    : robot.getNectarShooterRPMSetting());

            ui.update();
        }

        vision.close();
    }

    // --- Hooks for test OpModes that extend this TeleOp (e.g. DetectorTest). No-ops here. ---

    /** Called once after the telemetry is built, before INIT starts looping. */
    protected void onUiReady(RobotTelemetry ui) {
    }

    /** Called every loop (INIT and RUN) right after {@code vision.update()}. */
    protected void onVisionUpdated() {
    }

    /** Extra text appended to the header line (INIT and RUN). Start it with " | ". */
    protected String headerExtra() {
        return "";
    }
}
