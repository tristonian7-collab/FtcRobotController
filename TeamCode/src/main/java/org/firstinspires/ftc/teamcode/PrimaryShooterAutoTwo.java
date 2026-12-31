package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "primaryshooterautotwo".
 * <p>
 * Start: tile C1, robot's PHYSICAL FRONT facing the far wall (row 6) - same as
 * primaryshooterautoone. Field grid per the game manual (section 9.4): columns A-F left to right
 * and rows 1-6 audience to far wall, as seen from the audience. One TILE = 24in (~61cm).
 * <p>
 * Path (physical directions):
 * 1. Ramp UP and both gates closed during INIT. On PLAY, spin up the pollen shooter and shoot (C1).
 * 2. Lower the ramp while moving forward half a tile + 15cm, then left 3 tiles (to column A),
 *    back half a tile + 30cm (A1 corner).
 * 3. Park on A5: raise the ramp while moving forward 4 tiles (A1 -> A5).
 * <p>
 * DIRECTION NOTE: RobotHardware's "forward" is the robot's physical BACK (and so its left/right
 * are swapped too). Every move below calls the OPPOSITE RobotHardware method from the physical
 * direction in its log line, e.g. physical forward = moveBackward().
 * <p>
 * GATE RULE: Autonomous only ever shoots through the POLLEN gate. The nectar gate is TeleOp-only
 * and stays closed for the whole run.
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 * <p>
 * FILE RULE: Movement distances are NOT declared as constants at the top of this file. Each
 * distance lives in a local variable declared right next to the movement that uses it, so the
 * path can be read (and tuned) top-to-bottom in one place.
 */
//@Autonomous(name = "primaryshooterautotwo", group = "StarterBot")
public class PrimaryShooterAutoTwo extends LinearOpMode {

    // --- Adjustable Constants ---
    // INIT delay before commanding the gates, so they do not snap the instant INIT is pressed.
    public static final long INIT_GATE_DELAY_MS = 2000;

    // How long to run the intake + pollen shooter with the pollen gate open.
    public static final double SHOOT_DURATION_SECONDS = 5.0;

    // Extra power added to RobotHardware.DRIVE_SPEED for forward/backward legs only
    // (0.5 + 0.5 = 1.0 = full power). Strafes and turns are unchanged.
    public static final double FORWARD_BACKWARD_EXTRA_POWER = 0.5;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private RobotTelemetry ui;
    private CommandView log;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("primaryshooterautotwo: INIT");

        log.add("Waiting %.1fs before setting gates", INIT_GATE_DELAY_MS / 1000.0);
        pause(INIT_GATE_DELAY_MS);

        log.add("Nectar gate closed");
        robot.closeNectarGate();
        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        log.add("Ramp start (stowed + 15deg back)");
        robot.autoStartRamp();

        vision.init(hardwareMap, /* enableLiveView = */ true);
        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // INIT loop: keep telemetry live and the D-pad view toggle responsive before PLAY.
        // Home (guide/PS) toggles the alliance RED <-> BLUE (status light shows it).
        boolean lastHome = false;
        while (!isStarted() && !isStopRequested()) {
            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                vision.toggleAlliance();
                log.add("Alliance -> %s", vision.getAlliance());
            }
            lastHome = home;
            ui.setHeader("primaryshooterautotwo: INIT | Team: %s (Home to switch)",
                    vision.getAlliance());
            tick();
            idle();
        }
        vision.start(); // locks the alliance; light switches to the RUN rules

        if (opModeIsActive()) {
            ui.setHeader("primaryshooterautotwo: RUNNING");

            log.add("Pollen shooter spin-up");
            robot.startPollenShooter();

            // Intake runs for the WHOLE run (on at PLAY, off at the very end).
            log.add("Intake on (whole run)");
            robot.startIntake();
            // No fixed spin-up delay: firePollenShooter() waits for the flywheel to reach speed.

            // --- Shot (C1) ---
            ui.setHeader("primaryshooterautotwo: shooting");
            firePollenShooter();

            // setPosition() is non-blocking, so the ramp swings down during the drive below.
            log.add("Ramp down (while moving)");
            robot.deployRamp();
            double forwardCm = 45.0; // half a TILE + 15cm, C1 -> C1.5
            log.add("Real-forward %.0fcm", forwardCm);
            robot.moveBackward(forwardCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            double toColumnALeftCm = 233.0; // 3 TILES (to the column A wall)
            log.add("Real-left %.0fcm (to column A)", toColumnALeftCm);
            robot.moveRight(toColumnALeftCm);
            robot.stopDrive();
            pause(250);

            double backCm = 60.0; // half a TILE + 30cm extra -> A1 corner
            log.add("Real-back %.0fcm (to A1)", backCm);
            robot.moveForward(backCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            long firstCornerWaitMs = 1000; // wait at the A1 corner (was 250ms)
            log.add("Waiting %.1fs at A1 corner", firstCornerWaitMs / 1000.0);
            pause(firstCornerWaitMs);
            robot.moveLeft(30);
            // --- Park on A5 ---
            ui.setHeader("primaryshooterautotwo: parking");
            log.add("Ramp up (while parking)");
            robot.stowRamp();
            double parkForwardCm = 244.0; // 4 TILES, A1 -> A5
            log.add("Park: real-forward %.0fcm (to A5)", parkForwardCm);
            robot.moveBackward(parkForwardCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();

            // Flywheel and intake run for the WHOLE run; stop both only at the very end.
            log.add("Intake off");
            robot.stopIntake();
            log.add("Pollen shooter off");
            robot.stopPollenShooter();

            log.add("Done");
            ui.setHeader("primaryshooterautotwo: done");
            pause(500);
        }

        vision.close();
    }

    /**
     * Fires through the POLLEN gate: intake on, open the pollen gate, run intake + pollen shooter
     * for SHOOT_DURATION_SECONDS, then close the gate. The intake is NOT stopped here - it runs for
     * the whole run.
     */
    private void firePollenShooter() {
        robot.startIntake();

        // Speed based (not time based): hold the gate closed until the flywheel is at target speed.
        robot.startPollenShooter();
        log.add("Waiting for pollen shooter %.1f RPM", RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM);
        robot.waitForPollenShooterReady();
        log.add("Pollen shooter at %.1f RPM", robot.getPollenShooterRPM());

        if (robot.isPollenGatePresent()) {
            log.add("Pollen gate open");
            robot.pressPollenFeeder();
            pause(500);
        }

        log.add("Firing %.1fs", SHOOT_DURATION_SECONDS);
        ElapsedTime fireTimer = new ElapsedTime();
        while (opModeIsActive() && fireTimer.seconds() < SHOOT_DURATION_SECONDS) {
            robot.startIntake();
            robot.startPollenShooter();
            ui.setHeader("primaryshooterautotwo: firing %.1f / %.1fs",
                    fireTimer.seconds(), SHOOT_DURATION_SECONDS);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        pause(250); // let the gate finish closing
    }

    /** One loop's worth of non-blocking housekeeping: refresh vision, render the Driver Hub. */
    private void tick() {
        vision.update();
        ui.update();
    }

    /**
     * Replacement for sleep() that keeps telemetry and the view toggle responsive. Works in
     * both INIT and RUN (stops early only if STOP is pressed).
     */
    private void pause(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (!isStopRequested() && timer.milliseconds() < ms) {
            tick();
            idle();
        }
    }
}
