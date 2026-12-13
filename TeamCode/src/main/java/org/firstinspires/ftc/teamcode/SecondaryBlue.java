package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "secondaryblue". Identical to "secondaryred" ({@link SecondaryParking})
 * except it only reacts to BLUE alliance AprilTags.
 * Logic:
 * 1. Ramp UP (stowed) during INIT. On PLAY, spin up the pollen shooter flywheel (gate stays closed,
 *    nothing fires) and watch for a BLUE alliance AprilTag ("code") for up to
 *    APRILTAG_WAIT_SECONDS.
 * 2. If a BLUE code is seen in that window (BLUE AUDIENCE / BLUE SCORING group, or a single tag
 *    with ID 38-45). RED tags (30-37) and non-BioBuzz tags are ignored:
 *    a. Shoot (via the POLLEN gate; the nectar gate stays closed).
 *    b. Backward half a tile, lower the ramp, left half a tile, forward half a tile.
 *    c. Square against the wall (see squareAgainstWall), then run the intake for
 *       INTAKE_COLLECT_SECONDS to collect pollen.
 *    d. Raise the ramp and go straight to parking (no return trip, no second shot).
 * 3. If no blue code is seen (including if the webcam isn't mounted/configured), skip all of the
 *    above.
 * 4. Either way, park on the same spot - left (183cm from the start, or 153cm after the
 *    pickup, which already moved half a tile that way), then 61cm backward. The ramp is up by
 *    now, so it can't hit the wall.
 * 5. Finally, move 30cm to the real-right.
 * <p>
 * INTAKE RULE: the intake runs for the WHOLE run, from PLAY until the end of the path.
 * <p>
 * DIRECTION NOTE: RobotHardware's "forward" is the robot's physical BACK. The steps above are
 * written in RobotHardware terms, so the robot's real front/left/right is the opposite of every
 * moveForward/moveBackward/moveLeft/moveRight call in this file. (Physically: shoot, real-
 * forward half a tile, ramp down, real-right half a tile, real-back half a tile, intake, ramp
 * up, then park real-right (the rest of 3 tiles from the start) and real-forward 1 tile.)
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 * <p>
 * FILE RULE: Movement distances are NOT declared as constants at the top of this file. Each
 * distance lives in a local variable declared right next to the movement that uses it, so the
 * path can be read (and tuned) top-to-bottom in one place.
 */
@Autonomous(name = "secondaryblue", group = "StarterBot")
public class SecondaryBlue extends LinearOpMode {

    // --- Adjustable Constants ---
    // Only tags from this alliance trigger the shot; all others are ignored.
    public static final RobotVision.Alliance TARGET_ALLIANCE = RobotVision.Alliance.BLUE;

    // How long to watch for a code before giving up and just parking.
    public static final double APRILTAG_WAIT_SECONDS = 10.0;

    // How long to run the intake/feeder group once we decide to fire.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.

    // How long to run the intake to collect pollen after the half-tile pickup maneuver.
    public static final double INTAKE_COLLECT_SECONDS = 1.0;

    // Wall squaring: gently push the robot's physical BACK into the wall to straighten it out.
    // Low power so the wheels slip instead of the robot climbing/bouncing; tune on the field.
    public static final double WALL_SQUARE_POWER = 0.35;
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
        vision.setAlliance(TARGET_ALLIANCE); // status light shows it during INIT

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("secondaryblue: INIT");

        // GATE RULE: Autonomous only shoots through the POLLEN gate; the nectar gate is
        // TeleOp-only and stays closed for the whole run.
        log.add("Nectar gate closed");
        robot.closeNectarGate();
        log.add("Pollen feeder resting");
        robot.releasePollenFeeder();
        log.add("Ramp start (stowed + 15deg back)");
        robot.autoStartRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed - will just park");
        }

        // INIT loop: keep telemetry live and the D-pad view toggle responsive before PLAY.
        while (!isStarted() && !isStopRequested()) {
            tick();
            idle();
        }

        vision.start(); // locks the alliance; light switches to the RUN rules

        if (opModeIsActive()) {
            ui.setHeader("secondaryblue: RUNNING");

            // INTAKE RULE: intake stays on for the whole run (stopped only at the very end).
            log.add("Intake on (whole run)");
            robot.startIntake();

            log.add("Pollen shooter spin-up");
            robot.startPollenShooter();

            log.add("Watching for %s code (%.0fs)", TARGET_ALLIANCE, APRILTAG_WAIT_SECONDS);
            boolean codeSeen = false;
            ElapsedTime tagTimer = new ElapsedTime();
            while (opModeIsActive() && tagTimer.seconds() < APRILTAG_WAIT_SECONDS) {
                ui.setHeader("secondaryblue: watching for %s code %.1f / %.0fs",
                        TARGET_ALLIANCE, tagTimer.seconds(), APRILTAG_WAIT_SECONDS);
                tick();
                // Only BLUE tags count (IDs 38-45); red and unknown tags are ignored.
                if (vision.isAllianceSeen(TARGET_ALLIANCE)) {
                    codeSeen = true;
                    break;
                }
                idle();
            }

            // Blue April tag code seen,
            if (codeSeen) {
                // --- Shot 1 ---
                log.add("%s code SEEN: %s - firing", TARGET_ALLIANCE,
                        describe(vision.getClosest(TARGET_ALLIANCE)));
                ui.setHeader("secondaryblue: code seen - firing");
                firePollenShooter();

                // --- Pickup maneuver (half a 24in / ~61cm TILE per leg) ---
                double pickupBackwardCm = 30.0;
                log.add("Pickup: backward %.0fcm", pickupBackwardCm);
                robot.moveBackward(pickupBackwardCm);
                robot.stopDrive();
                pause(250);

                log.add("Ramp down");
                robot.deployRamp();
                pause(250);

                double pickupLeftCm = 60.0; // 1 TILE (was half a tile; fell short of the flower)
                log.add("Pickup: left %.0fcm", pickupLeftCm);
                robot.moveLeft(pickupLeftCm);
                robot.stopDrive();
                pause(250);

                double pickupForwardCm = 30.0; // undoes the backward leg
                log.add("Pickup: forward %.0fcm", pickupForwardCm);
                robot.moveForward(pickupForwardCm);
                robot.stopDrive();
                squareAgainstWall();

                // Intake is already running (INTAKE RULE); just hold here to collect.
                log.add("Intake collect %.1fs", INTAKE_COLLECT_SECONDS);
                pause((long) (INTAKE_COLLECT_SECONDS * 1000));

                // Flower collected - go straight to parking (no return trip, no 2nd shot).
                // Raise the ramp before parking so it can't hit the wall.
                log.add("Ramp up");
                robot.stowRamp();
                pause(250);
            } else {
                log.add("%s code NOT seen in %.0fs - skip shot", TARGET_ALLIANCE,
                        APRILTAG_WAIT_SECONDS);
            }

            log.add("Pollen shooter off");
            robot.stopPollenShooter();

            log.add("Pollen feeder resting");
            robot.releasePollenFeeder();

            ui.setHeader("secondaryblue: parking");
            // Physical park (RobotHardware calls are reversed), measured from the starting
            // position. After the pickup the robot is already 60cm to the real-right of the start,
            // so it only needs the remaining distance.
            //   - Code seen:     RIGHT, then FORWARD.
            //   - Code NOT seen: FORWARD, then RIGHT.
            double parkRealRightCm = codeSeen
                    ? 153.0  // 3.5 TILES minus the 60cm already covered by the pickup
                    : 213.0; // 3.5 x 24in TILES from the starting position (was 3; fell short)
            double parkRealForwardCm = codeSeen
                    ? 61.0  // 1 x 24in TILE
                    : 46.0; // 1 TILE minus 15cm (no shot: first move is this forward leg)

            if (codeSeen) {
                log.add("Park: real-right %.0fcm", parkRealRightCm);
                robot.moveLeft(parkRealRightCm);
                robot.stopDrive();
                pause(250);

                log.add("Park: real-forward %.0fcm", parkRealForwardCm);
                robot.moveBackward(parkRealForwardCm);
                robot.stopDrive();
            } else {
                log.add("Park: real-forward %.0fcm", parkRealForwardCm);
                robot.moveBackward(parkRealForwardCm);
                robot.stopDrive();
                pause(250);

                log.add("Park: real-right %.0fcm", parkRealRightCm);
                robot.moveLeft(parkRealRightCm);
                robot.stopDrive();
            }
            pause(250);

            // Final leg: real-right (RobotHardware moveLeft, see DIRECTION NOTE).
            double finalRealRightCm = 30.0;
            log.add("Final: real-right %.0fcm", finalRealRightCm);
            robot.moveLeft(finalRealRightCm);
            robot.stopDrive();

            log.add("Intake off");
            robot.stopIntake();

            log.add("Done");
            ui.setHeader("secondaryblue: done");
            pause(500);
        }

        vision.close();
    }

    /**
     * Opens the POLLEN gate (pollen feeder pressed), runs the intake group for
     * SHOOT_DURATION_SECONDS to fire, then closes the pollen gate again. The nectar gate is
     * left closed. The intake is left running afterwards (INTAKE RULE).
     */
    private void firePollenShooter() {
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
            robot.startPollenShooter();
            ui.setHeader("secondaryblue: firing %.1f / %.1fs", fireTimer.seconds(), SHOOT_DURATION_SECONDS);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        pause(250); // let the gate finish closing
        // Intake intentionally NOT stopped here: it runs for the whole run (INTAKE RULE).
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
