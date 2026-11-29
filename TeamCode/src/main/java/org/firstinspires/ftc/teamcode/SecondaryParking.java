package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "secondaryparking".
 * Logic:
 * 1. Ramp UP (stowed) during INIT. On PLAY, spin up the shooter flywheel (gate stays closed,
 *    nothing fires) and watch for an AprilTag ("code") for up to APRILTAG_WAIT_SECONDS.
 * 2. If any code is seen in that window (hive, audience group, or stray single tag):
 *    a. Shoot (via the POLLEN gate; the nectar gate stays closed).
 *    b. Backward half a tile, lower the ramp, left half a tile, forward half a tile.
 *    c. Square against the wall (see squareAgainstWall), then run the intake for
 *       INTAKE_COLLECT_SECONDS to collect pollen.
 *    d. Raise the ramp while replaying the pickup legs in reverse (backward, right, forward
 *       half a tile each - no intake timer) to return to the starting position.
 *    e. Square against the wall again, then shoot again.
 * 3. If no code is seen (including if the webcam isn't mounted/configured), skip all of the
 *    above.
 * 4. Either way, park - 183cm left, then 61cm backward. The ramp is already up by now, so
 *    it can't hit the wall.
 * <p>
 * DIRECTION NOTE: RobotHardware's "forward" is the robot's physical BACK. The steps above are
 * written in RobotHardware terms, so the robot's real front/left/right is the opposite of every
 * moveForward/moveBackward/moveLeft/moveRight call in this file. (Physically: shoot, real-
 * forward half a tile, ramp down, real-right half a tile, real-back half a tile, intake, ramp
 * up while returning real-forward, real-left, real-back half a tile each to start, shoot, then park real-right 3 tiles and real-forward
 * 1 tile.)
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 * <p>
 * FILE RULE: Movement distances are NOT declared as constants at the top of this file. Each
 * distance lives in a local variable declared right next to the movement that uses it, so the
 * path can be read (and tuned) top-to-bottom in one place.
 */
@Autonomous(name = "secondaryparking", group = "StarterBot")
public class SecondaryParking extends LinearOpMode {

    // --- Adjustable Constants ---
    // How long to watch for a code before giving up and just parking.
    public static final double APRILTAG_WAIT_SECONDS = 10.0;

    // How long to run the intake/feeder group once we decide to fire.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.

    // How long to run the intake to collect pollen after the half-tile pickup maneuver.
    public static final double INTAKE_COLLECT_SECONDS = 1.0;

    // Wall squaring: gently push the robot's physical BACK into the wall to straighten it out.
    // Low power so the wheels slip instead of the robot climbing/bouncing; tune on the field.
    public static final double WALL_SQUARE_POWER = 0.25;
    public static final long WALL_SQUARE_MS = 700;
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private RobotTelemetry ui;
    private CommandLog log;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("secondaryparking: INIT");

        // GATE RULE: Autonomous only shoots through the POLLEN gate; the nectar gate is
        // TeleOp-only and stays closed for the whole run.
        log.add("Nectar gate closed");
        robot.closeNectarGate();
        log.add("Pollen feeder resting");
        robot.releasePollenFeeder();
        log.add("Ramp up");
        robot.stowRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed - will just park");
        }

        // INIT loop: keep telemetry live and the D-pad view toggle responsive before PLAY.
        while (!isStarted() && !isStopRequested()) {
            tick();
            idle();
        }

        if (opModeIsActive()) {
            ui.setHeader("secondaryparking: RUNNING");

            log.add("Shooter spin-up");
            robot.startShooter();

            log.add("Watching for code (%.0fs)", APRILTAG_WAIT_SECONDS);
            boolean codeSeen = false;
            ElapsedTime tagTimer = new ElapsedTime();
            while (opModeIsActive() && tagTimer.seconds() < APRILTAG_WAIT_SECONDS) {
                ui.setHeader("secondaryparking: watching for code %.1f / %.0fs",
                        tagTimer.seconds(), APRILTAG_WAIT_SECONDS);
                tick();
                // Fires on ANY code (hive, audience, or stray single tag), as before.
                if (vision.isCodeSeen()) {
                    codeSeen = true;
                    break;
                }
                idle();
            }

            // April tag code seen,
            if (codeSeen) {
                // --- Shot 1 ---
                log.add("Code SEEN: %s - firing", describe(vision.getPrimary()));
                ui.setHeader("secondaryparking: code seen - firing");
                fireShooter();

                // --- Pickup maneuver (half a 24in / ~61cm TILE per leg) ---
                double pickupBackwardCm = 30.0;
                log.add("Pickup: backward %.0fcm", pickupBackwardCm);
                robot.moveBackward(pickupBackwardCm);
                robot.stopDrive();
                pause(250);

                log.add("Ramp down");
                robot.deployRamp();
                pause(250);

                double pickupLeftCm = 30.0;
                log.add("Pickup: left %.0fcm", pickupLeftCm);
                robot.moveLeft(pickupLeftCm);
                robot.stopDrive();
                pause(250);

                double pickupForwardCm = 30.0; // undoes the backward leg
                log.add("Pickup: forward %.0fcm", pickupForwardCm);
                robot.moveForward(pickupForwardCm);
                robot.stopDrive();
                squareAgainstWall();

                log.add("Intake collect %.1fs", INTAKE_COLLECT_SECONDS);
                robot.startIntake();
                pause((long) (INTAKE_COLLECT_SECONDS * 1000));
                robot.stopIntake();

                // --- Return to starting position: replay the pickup legs in reverse ---
                // (last leg first, each in the opposite direction; the intake timer is not replayed)
                // Raise the ramp WHILE driving back (not while parking) so it can't hit the wall.
                // setPosition() is non-blocking, so the servo swings up during the legs below.
                log.add("Ramp up (while returning)");
                robot.stowRamp();

                double returnBackwardCm = 30.0; // undoes pickup forward
                log.add("Return: backward %.0fcm", returnBackwardCm);
                robot.moveBackward(returnBackwardCm);
                robot.stopDrive();
                pause(250);

                double returnRightCm = 30.0; // undoes pickup left
                log.add("Return: right %.0fcm", returnRightCm);
                robot.moveRight(returnRightCm);
                robot.stopDrive();
                pause(250);

                double returnForwardCm = 30.0; // undoes pickup backward
                log.add("Return: forward %.0fcm", returnForwardCm);
                robot.moveForward(returnForwardCm);
                robot.stopDrive();
                squareAgainstWall();

                // --- Shot 2 ---
                log.add("Firing again");
                ui.setHeader("secondaryparking: firing again");
                fireShooter();
            } else {
                log.add("Code NOT seen in %.0fs - skip shot", APRILTAG_WAIT_SECONDS);
            }

            log.add("Shooter off");
            robot.stopShooter();

            log.add("Pollen feeder resting");
            robot.releasePollenFeeder();

            ui.setHeader("secondaryparking: parking");
            // Physical: 3 tiles RIGHT, then 1 tile FORWARD (RobotHardware calls are reversed).
            double parkRealRightCm = 183.0; // 3 x 24in TILES
            log.add("Park: real-right %.0fcm", parkRealRightCm);
            robot.moveLeft(parkRealRightCm);
            robot.stopDrive();
            pause(250);

            double parkRealForwardCm = 61.0; // 1 x 24in TILE
            log.add("Park: real-forward %.0fcm", parkRealForwardCm);
            robot.moveBackward(parkRealForwardCm);
            robot.stopDrive();

            log.add("Done");
            ui.setHeader("secondaryparking: done");
            pause(500);
        }

        vision.close();
    }

    /**
     * Opens the POLLEN gate (pollen feeder pressed), runs the intake group for
     * SHOOT_DURATION_SECONDS to fire, then closes the pollen gate again. The nectar gate is
     * left closed.
     */
    private void fireShooter() {
        // Intake runs for the WHOLE firing period: from before the gate opens until after it closes.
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
            ui.setHeader("secondaryparking: firing %.1f / %.1fs", fireTimer.seconds(), SHOOT_DURATION_SECONDS);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        pause(250); // let the gate finish closing before the intake stops

        log.add("Intake off");
        robot.stopIntake();
    }

    /**
     * Re-squares the robot by pressing its physical BACK against the wall at WALL_SQUARE_POWER
     * for WALL_SQUARE_MS, then stopping and settling. Physical back = RobotHardware "forward"
     * (see DIRECTION NOTE), so this is a positive forward drive.
     */
    private void squareAgainstWall() {
        log.add("Square: press back into wall %dms", WALL_SQUARE_MS);
        robot.driveMecanum(WALL_SQUARE_POWER, 0.0, 0.0);
        pause(WALL_SQUARE_MS);
        robot.stopDrive();
        pause(250);
    }

    /** One loop's worth of non-blocking housekeeping: refresh vision, render the Driver Hub. */
    private void tick() {
        vision.update();
        ui.update();
    }

    /** Replacement for sleep() that keeps telemetry and the view toggle responsive. */
    private void pause(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            tick();
            idle();
        }
    }

    private static String describe(RobotVision.SeenCode code) {
        if (code == null) return "?";
        if (!code.isCluster) return code.name;
        return String.format(java.util.Locale.US, "%d-%d %s %d/%d",
                code.firstId, code.lastId, code.name, code.tagsSeen, code.tagsTotal);
    }
}
