package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.targeting.ShotSpots;
import org.firstinspires.ftc.teamcode.targeting.ShotAligner;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "primaryshooterautoone".
 * <p>
 * Start: tile C1, robot's PHYSICAL FRONT facing the far wall (row 6). Field grid per the game
 * manual (section 9.4): columns A-F left to right and rows 1-6 audience to far wall, as seen from
 * the audience. One TILE = 24in (~61cm).
 * <p>
 * Path (physical directions):
 * 1. Ramp UP during INIT. On PLAY, spin up the pollen shooter, then shoot (C1).
 * 2. Forward half a tile + 15cm, then left 3 tiles (to the column A wall) while lowering the
 *    ramp, then back half a tile + 30cm into the A1 corner.
 * 3. Hold in place for PICKUP_HOLD_MS.
 * 4. Go straight from the corner to the starting position (right 3 tiles, same row - no
 *    forward/backward move), raising the ramp while moving.
 * 5. Forward 4.5 tiles (stopping half a tile short of the wall), rotate 180 degrees (now
 *    facing the audience), back half a tile into C6, then watch for an
 *    AprilTag for up to C6_APRILTAG_WAIT_SECONDS. Shoot only if one is seen; otherwise skip
 *    the shot and go straight to parking.
 * 6. Park on A5: forward 1 tile (C6 -> C5), then right 2 tiles (C5 -> A5).
 * <p>
 * Before each shot the robot aligns on the closest logged shooting spot with {@link ShotAligner}
 * (same code as TeleOp Square), for up to ALIGN_TIMEOUT_SECONDS. If no full alliance tag group is
 * in view it skips alignment quickly and shoots from where it is.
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

    // How long to run the intake + pollen shooter with the pollen gate open, per shot.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // How long to hold still at A1 (ramp down) before heading back to the starting position.
    public static final long PICKUP_HOLD_MS = 1000;

    // How long to watch for an AprilTag at C6 before skipping the 2nd shot and parking.
    public static final double C6_APRILTAG_WAIT_SECONDS = 0.5;

    // Max time to spend aligning on a shooting spot before each shot.
    public static final double ALIGN_TIMEOUT_SECONDS = 2.0;

    // Extra power added to RobotHardware.DRIVE_SPEED for forward/backward legs only
    // (0.5 + 0.5 = 1.0 = full power). Strafes are unchanged.
    public static final double FORWARD_BACKWARD_EXTRA_POWER = 0.5;

    // Extra power added to RobotHardware.TURN_SPEED for the 180-degree spin (0.33 + 0.5 = 0.83).
    public static final double TURN_EXTRA_POWER = 0.5;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private final ShotAligner aligner = new ShotAligner(robot, vision);
    private RobotTelemetry ui;
    private CommandView log;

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
            ui.setHeader("primaryshooterautoone: INIT | Team: %s (Home to switch)",
                    vision.getAlliance());
            tick();
            idle();
        }
        vision.start(); // locks the alliance; light switches to the RUN rules

        if (opModeIsActive()) {
            ui.setHeader("primaryshooterautoone: RUNNING");

            log.add("Pollen shooter spin-up");
            robot.startPollenShooter();

            // Intake runs for the WHOLE run (on at PLAY, off at the very end).
            log.add("Intake on (whole run)");
            robot.startIntake();
            // No fixed spin-up delay: firePollenShooter() waits for the flywheel to reach speed.

            // --- Shot 1 (C1) ---
            ui.setHeader("primaryshooterautoone: shot 1");
            firePollenShooter();

            // --- To column A and pick up ---
            double toPickupForwardCm = 45.0; // half a TILE + 15cm
            log.add("Real-forward %.0fcm", toPickupForwardCm);
            robot.moveBackward(toPickupForwardCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            // Ramp swings down DURING the side move (setPosition() is non-blocking).
            log.add("Ramp down (while moving)");
            robot.deployRamp();
            double toColumnALeftCm = 233.0; // 3 TILES (to the column A wall)
            log.add("Real-left %.0fcm (to column A)", toColumnALeftCm);
            robot.moveRight(toColumnALeftCm);
            robot.stopDrive();
            pause(250);

            double toA1BackCm = 60.0; // half a TILE + 30cm extra, into the A1 corner
            log.add("Real-back %.0fcm (to A1 corner)", toA1BackCm);
            robot.moveForward(toA1BackCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            log.add("Hold %.1fs", PICKUP_HOLD_MS / 1000.0);
            pause(PICKUP_HOLD_MS);

            // --- Corner -> starting position: one straight sideways move ---
            // A1 and the starting position are in the same row, so no forward/backward move.
            // Ramp swings up during the move.
            log.add("Ramp up (while moving)");
            robot.stowRamp();
            double toStartRightCm = 233.0; // 3 TILES, straight back to the starting position
            log.add("Real-right %.0fcm (corner -> start)", toStartRightCm);
            robot.moveLeft(toStartRightCm);
            robot.stopDrive();
            pause(250);

            // --- C1 -> C6 ---
            // Stop half a TILE short of C6 so the robot has room to turn without hitting the wall.
            double toC6ForwardCm = 275.0; // 4.5 TILES, row 1 -> half a tile short of C6
            log.add("Real-forward %.0fcm (short of C6)", toC6ForwardCm);
            robot.moveBackward(toC6ForwardCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            // --- Turn around, back into C6, and shoot ---
            double rotateDeg = 220.0; // commanded turn (was 200) to land a true 180deg
            log.add("Rotate %.0fdeg (for 180deg)", rotateDeg);
            robot.turnLeft(rotateDeg, TURN_EXTRA_POWER);

            // Now facing the audience, so physical BACK is toward the far wall / C6.
            double intoC6BackCm = 30.0; // half a TILE -> C6
            log.add("Real-back %.0fcm (to C6)", intoC6BackCm);
            robot.moveForward(intoC6BackCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            // Only take the 2nd shot if an AprilTag is seen within C6_APRILTAG_WAIT_SECONDS.
            log.add("Watching for code (%.1fs)", C6_APRILTAG_WAIT_SECONDS);
            boolean codeSeen = false;
            ElapsedTime tagTimer = new ElapsedTime();
            while (opModeIsActive() && tagTimer.seconds() < C6_APRILTAG_WAIT_SECONDS) {
                ui.setHeader("primaryshooterautoone: watching for code %.1f / %.1fs",
                        tagTimer.seconds(), C6_APRILTAG_WAIT_SECONDS);
                tick();
                if (vision.isCodeSeen()) {
                    codeSeen = true;
                    break;
                }
                idle();
            }

            if (codeSeen) {
                log.add("Code SEEN - shot 2");
                ui.setHeader("primaryshooterautoone: shot 2");
                firePollenShooter();
            } else {
                log.add("Code NOT seen in %.1fs - skip shot 2", C6_APRILTAG_WAIT_SECONDS);
            }

            // --- Park on A5 ---
            // Now facing the audience: row 5 is physically FORWARD, column A is to the RIGHT.
            // Step off the far wall first so the long strafe doesn't scrape it.
            ui.setHeader("primaryshooterautoone: parking");
            double parkForwardCm = 61.0; // 1 TILE, C6 -> C5
            log.add("Park: real-forward %.0fcm (to C5)", parkForwardCm);
            robot.moveBackward(parkForwardCm, FORWARD_BACKWARD_EXTRA_POWER);
            robot.stopDrive();
            pause(250);

            double parkRightCm = 122.0; // 2 TILES, C5 -> A5
            log.add("Park: real-right %.0fcm (to A5)", parkRightCm);
            robot.moveLeft(parkRightCm);
            robot.stopDrive();

            // Flywheel and intake run for the WHOLE run; stop both only at the very end.
            log.add("Intake off");
            robot.stopIntake();
            log.add("Pollen shooter off");
            robot.stopPollenShooter();

            log.add("Done");
            ui.setHeader("primaryshooterautoone: done");
            pause(500);
        }

        vision.close();
    }

    /**
     * Fires through the POLLEN gate: intake on, open the pollen gate, run intake + pollen shooter
     * for SHOOT_DURATION_SECONDS, then close the gate. The intake is NOT stopped here - it runs for
     * the whole run. The pollen shooter is left spinning.
     */
    private void firePollenShooter() {
        robot.startIntake();

        // Square up on the closest logged shooting spot (no-op if no full tag group is in view).
        ui.setHeader("primaryshooterautoone: aligning");
        boolean aligned = aligner.alignBlocking(this, ALIGN_TIMEOUT_SECONDS, this::tick);
        ShotSpots.Spot spot = aligner.getSpot();
        log.add(aligned ? "Aligned on %s" : spot != null ? "Align timeout (%s)" : "No tag group - no align",
                spot != null ? spot.tile : "");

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
            ui.setHeader("primaryshooterautoone: firing %.1f / %.1fs",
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
        aligner.updateStatus(); // GREEN / ORANGE targeting light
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
