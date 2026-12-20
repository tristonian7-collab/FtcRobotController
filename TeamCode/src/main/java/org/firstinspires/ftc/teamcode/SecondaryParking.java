package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "secondaryparking" (replaces the old "secondaryred" and
 * "secondaryblue").
 * <p>
 * ALLIANCE: selected during INIT, same as MecanumStraferChassis. Starts RED; Home / PS / guide
 * (press) switches RED &lt;-&gt; BLUE. The status light shows the selected alliance color during
 * INIT. Locked once PLAY is pressed. The path is the same for both alliances.
 * <p>
 * Logic:
 * 1. Ramp UP (stowed) during INIT. On PLAY, spin up the pollen shooter flywheel (gate stays closed,
 *    nothing fires) and watch for an AprilTag ("code") of the selected alliance for up to
 *    APRILTAG_WAIT_SECONDS.
 * 2. If a code of our alliance is seen in that window (RED: RED SCORING / RED AUDIENCE group or a
 *    single tag 30-37; BLUE: BLUE AUDIENCE / BLUE SCORING group or a single tag 38-45). The other
 *    alliance's tags and non-BioBuzz tags are ignored:
 *    a. Shoot (via the POLLEN gate; the nectar gate stays closed).
 *    b. Backward half a tile, lower the ramp, left half a tile, forward half a tile.
 *    c. Square against the wall (see squareAgainstWall), then run the intake for
 *       INTAKE_COLLECT_SECONDS to collect pollen.
 *    d. Raise the ramp and go straight to parking (no return trip, no second shot).
 * 3. If no code of our alliance is seen (including if the webcam isn't mounted/configured), skip all of the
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
@Autonomous(name = "secondaryparking", group = "StarterBot")
public class SecondaryParking extends LinearOpMode {

    // --- Adjustable Constants ---
    // Alliance at the start of INIT (Home switches it; see ALLIANCE above).
    public static final RobotVision.Alliance DEFAULT_ALLIANCE = RobotVision.Alliance.RED;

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
    private CommandView log;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);
        vision.init(hardwareMap, /* enableLiveView = */ true);
        vision.setAlliance(DEFAULT_ALLIANCE); // status light shows it during INIT

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("secondaryparking: INIT | Team: %s (Home to switch)", vision.getAlliance());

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
        // Home (guide/PS) toggles the alliance RED <-> BLUE (status light shows it).
        boolean lastHome = false;
        while (!isStarted() && !isStopRequested()) {
            boolean home = gamepad1.guide;
            if (home && !lastHome) {
                vision.toggleAlliance();
                log.add("Alliance -> %s", vision.getAlliance());
            }
            lastHome = home;
            ui.setHeader("secondaryparking: INIT | Team: %s (Home to switch)",
                    vision.getAlliance());
            tick();
            idle();
        }

        vision.start(); // locks the alliance; light switches to the RUN rules
        // Only tags from the selected alliance trigger the shot; all others are ignored.
        final RobotVision.Alliance targetAlliance = vision.getAlliance();
        log.add("Alliance locked: %s", targetAlliance);

        if (opModeIsActive()) {
            ui.setHeader("secondaryparking: RUNNING | Team: %s", targetAlliance);

            // INTAKE RULE: intake stays on for the whole run (stopped only at the very end).
            log.add("Intake on (whole run)");
            robot.startIntake();

            log.add("Pollen shooter spin-up");
            robot.startPollenShooter();

            log.add("Watching for %s code (%.0fs)", targetAlliance, APRILTAG_WAIT_SECONDS);
            boolean codeSeen = false;
            ElapsedTime tagTimer = new ElapsedTime();
            while (opModeIsActive() && tagTimer.seconds() < APRILTAG_WAIT_SECONDS) {
                ui.setHeader("secondaryparking: watching for %s code %.1f / %.0fs",
                        targetAlliance, tagTimer.seconds(), APRILTAG_WAIT_SECONDS);
                tick();
                // Only our alliance's tags count; the other alliance's and unknown tags are ignored.
                if (vision.isAllianceSeen(targetAlliance)) {
                    codeSeen = true;
                    break;
                }
                idle();
            }

            // Our alliance's April tag code seen,
            if (codeSeen) {
                // --- Shot 1 ---
                log.add("%s code SEEN: %s - firing", targetAlliance,
                        describe(vision.getClosest(targetAlliance)));
                ui.setHeader("secondaryparking: code seen - firing");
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
                log.add("%s code NOT seen in %.0fs - skip shot", targetAlliance,
                        APRILTAG_WAIT_SECONDS);
            }

            log.add("Pollen shooter off");
            robot.stopPollenShooter();

            log.add("Pollen feeder resting");
            robot.releasePollenFeeder();

            ui.setHeader("secondaryparking: parking");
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
            ui.setHeader("secondaryparking: done");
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

        // Speed based (not time based): the flywheel has been spinning up since PLAY (during the
        // AprilTag scan); hold the gate closed until it is actually at target speed.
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
            ui.setHeader("secondaryparking: firing %.1f / %.1fs", fireTimer.seconds(), SHOOT_DURATION_SECONDS);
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
