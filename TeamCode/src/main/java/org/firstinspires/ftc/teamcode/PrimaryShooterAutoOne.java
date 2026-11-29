package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "primaryshooterautoone".
 * <p>
 * Start: tile C1, robot's PHYSICAL FRONT facing the far wall (row 6). Field grid per the game
 * manual (section 9.4): columns A-F left to right and rows 1-6 audience to far wall, as seen from
 * the audience. One TILE = 24in (~61cm).
 * <p>
 * Path (physical directions):
 * 1. Ramp UP during INIT. On PLAY, spin up the shooter, then shoot (C1).
 * 2. Forward half a tile, left 2 tiles (to column A), lower the ramp, forward half a tile (A2).
 * 3. Forward 4 tiles to A6, raising the ramp while moving.
 * 4. Right 2 tiles to C6.
 * 5. Rotate 180 degrees (now facing the audience) and shoot.
 * 6. Park on A5: forward 1 tile (C6 -> C5), then right 2 tiles (C5 -> A5).
 * <p>
 * GATE RULE: Autonomous only ever shoots through the POLLEN gate. The nectar gate is TeleOp-only
 * and stays closed for the whole run.
 * <p>
 * DIRECTION NOTE: RobotHardware's "forward" is the robot's physical BACK (and so its left/right
 * are swapped too). Every move below calls the OPPOSITE RobotHardware method from the physical
 * direction in its log line, e.g. physical forward = moveBackward().
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 * <p>
 * FILE RULE: Movement distances are NOT declared as constants at the top of this file. Each
 * distance lives in a local variable declared right next to the movement that uses it, so the
 * path can be read (and tuned) top-to-bottom in one place.
 */
@Autonomous(name = "primaryshooterautoone", group = "StarterBot")
public class PrimaryShooterAutoOne extends LinearOpMode {

    // --- Adjustable Constants ---
    // INIT delay before commanding the gates, so they do not snap the instant INIT is pressed.
    public static final long INIT_GATE_DELAY_MS = 2000;

    // How long to let the flywheel spin up after PLAY before the first shot.
    public static final long SHOOTER_SPIN_UP_MS = 2000;

    // How long to run the intake + shooter with the pollen gate open, per shot.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private RobotTelemetry ui;
    private CommandLog log;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("primaryshooterautoone: INIT");

        log.add("Waiting %.1fs before setting gates", INIT_GATE_DELAY_MS / 1000.0);
        pause(INIT_GATE_DELAY_MS);

        // Nectar gate stays closed for the whole run; shots go through the pollen gate.
        log.add("Nectar gate closed");
        robot.closeNectarGate();
        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        log.add("Ramp up");
        robot.stowRamp();

        vision.init(hardwareMap, /* enableLiveView = */ true);
        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // INIT loop: keep telemetry live and the D-pad view toggle responsive before PLAY.
        while (!isStarted() && !isStopRequested()) {
            tick();
            idle();
        }

        if (opModeIsActive()) {
            ui.setHeader("primaryshooterautoone: RUNNING");

            log.add("Shooter spin-up");
            robot.startShooter();
            pause(SHOOTER_SPIN_UP_MS);

            // --- Shot 1 (C1) ---
            ui.setHeader("primaryshooterautoone: shot 1");
            fireShooter();

            // --- To column A and pick up ---
            double toPickupForwardCm = 30.0; // half a TILE
            log.add("Real-forward %.0fcm", toPickupForwardCm);
            robot.moveBackward(toPickupForwardCm);
            robot.stopDrive();
            pause(250);

            double toColumnALeftCm = 122.0; // 2 TILES, C -> A
            log.add("Real-left %.0fcm (to column A)", toColumnALeftCm);
            robot.moveRight(toColumnALeftCm);
            robot.stopDrive();
            pause(250);

            log.add("Ramp down");
            robot.deployRamp();
            pause(250);

            double pickupForwardCm = 30.0; // half a TILE -> A2
            log.add("Real-forward %.0fcm (pickup)", pickupForwardCm);
            robot.moveBackward(pickupForwardCm);
            robot.stopDrive();
            pause(250);

            // --- A2 -> A6, ramp up while moving ---
            // setPosition() is non-blocking, so the ramp swings up during the drive below.
            log.add("Ramp up (while moving)");
            robot.stowRamp();
            double toA6ForwardCm = 244.0; // 4 TILES, row 2 -> row 6
            log.add("Real-forward %.0fcm (to A6)", toA6ForwardCm);
            robot.moveBackward(toA6ForwardCm);
            robot.stopDrive();
            pause(250);

            // --- A6 -> C6 ---
            double toC6RightCm = 122.0; // 2 TILES, A -> C
            log.add("Real-right %.0fcm (to C6)", toC6RightCm);
            robot.moveLeft(toC6RightCm);
            robot.stopDrive();
            pause(250);

            // --- Turn around and shoot (C6) ---
            log.add("Rotate 180deg");
            robot.turnLeft(180.0);

            ui.setHeader("primaryshooterautoone: shot 2");
            fireShooter();

            log.add("Shooter off");
            robot.stopShooter();

            // --- Park on A5 ---
            // Now facing the audience: row 5 is physically FORWARD, column A is to the RIGHT.
            // Step off the far wall first so the long strafe doesn't scrape it.
            ui.setHeader("primaryshooterautoone: parking");
            double parkForwardCm = 61.0; // 1 TILE, C6 -> C5
            log.add("Park: real-forward %.0fcm (to C5)", parkForwardCm);
            robot.moveBackward(parkForwardCm);
            robot.stopDrive();
            pause(250);

            double parkRightCm = 122.0; // 2 TILES, C5 -> A5
            log.add("Park: real-right %.0fcm (to A5)", parkRightCm);
            robot.moveLeft(parkRightCm);
            robot.stopDrive();

            log.add("Done");
            ui.setHeader("primaryshooterautoone: done");
            pause(500);
        }

        vision.close();
    }

    /**
     * Fires through the POLLEN gate: intake on, open the pollen gate, run intake + shooter for
     * SHOOT_DURATION_SECONDS, close the gate, then stop the intake. The intake runs for the whole
     * firing period. The shooter is left spinning.
     */
    private void fireShooter() {
        log.add("Intake on (firing)");
        robot.startIntake();

        if (robot.isPollenGatePresent()) {
            log.add("Pollen gate open");
            robot.pressPollenFeeder();
            pause(500);
        }

        log.add("Firing %.1fs", SHOOT_DURATION_SECONDS);
        ElapsedTime fireTimer = new ElapsedTime();
        while (opModeIsActive() && fireTimer.seconds() < SHOOT_DURATION_SECONDS) {
            robot.startIntake();
            robot.startShooter();
            ui.setHeader("primaryshooterautoone: firing %.1f / %.1fs",
                    fireTimer.seconds(), SHOOT_DURATION_SECONDS);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        pause(250); // let the gate finish closing before the intake stops

        log.add("Intake off");
        robot.stopIntake();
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
