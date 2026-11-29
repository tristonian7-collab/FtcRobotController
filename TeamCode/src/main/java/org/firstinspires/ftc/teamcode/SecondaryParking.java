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
 * 1. Power up the shooter flywheel (spin-up only - gate stays closed, nothing fires) and
 *    watch for an AprilTag ("code") for up to APRILTAG_WAIT_SECONDS.
 * 2. If any code is seen in that window (hive, audience group, or stray single tag):
 *    a. Open the gate and start the intake spinning, wait GATE_OPEN_WAIT_SECONDS, then do the
   *       initial backward movement, closing the gate right as that movement begins.
 *    b. Do the rest of the approach movement - left, forward (undoing the backward leg), then
 *       right (undoing the strafe) - to return to the exact spot the code was first seen at.
 *       The intake keeps running continuously through all of this.
 *    c. Once back at the original position, open the gate again, then nudge backward and
 *       forward the same distance, then fire the shooter.
 *    d. Run the parking movement.
 * 3. If no code is seen (including if the webcam isn't mounted/configured), skip the approach
 *    maneuver and firing entirely and just run the parking movement - 60cm backward, then
 *    180cm to the left.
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
    public static final double APRILTAG_WAIT_SECONDS = 15.0;

    // How long to run the intake/feeder group once we decide to fire.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // NOTE: Movement distances are intentionally NOT defined here - see FILE RULE above.

    // How long to wait after opening the gate before starting the initial movement.
    public static final double GATE_OPEN_WAIT_SECONDS = 5.0;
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

        // Keep the feeder gate closed so nothing can fire while the shooter spins up.
        log.add("Gate closed");
        robot.closeNectarGate();
        log.add("Pollen feeder resting");
        robot.releasePollenFeeder();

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
                log.add("Code SEEN: %s - firing", describe(vision.getPrimary()));
                robot.pressPollenFeeder();
                ui.setHeader("secondaryparking: code seen - firing");
                pause(500);

                log.add("Gate open + intake on");
                robot.openNectarGate();
                robot.startIntake();
                pause((long) (GATE_OPEN_WAIT_SECONDS * 1000));

                double preShotBackwardCm = 30.0;
                log.add("Pre-shot: backward %.0fcm, gate closing", preShotBackwardCm);
                robot.closeNectarGate();
                robot.moveBackward(preShotBackwardCm);
                robot.stopDrive();

                double preShotLeftCm = 20.0;
                log.add("Pre-shot: left %.0fcm", preShotLeftCm);
                robot.moveLeft(preShotLeftCm);
                robot.stopDrive();
                pause(250);

                double preShotForwardCm = 30.0; // undoes the backward leg
                log.add("Pre-shot: forward %.0fcm", preShotForwardCm);
                robot.moveForward(preShotForwardCm);
                robot.stopDrive();
                pause(250);

                double returnRightCm = 20.0; // undoes the left strafe
                log.add("Return: right %.0fcm", returnRightCm);
                robot.moveRight(returnRightCm);
                robot.stopDrive();
                pause(250);

                log.add("Gate open");
                robot.openNectarGate();

                double nudgeBackCm = 10.0;
                log.add("Nudge: back %.0fcm", nudgeBackCm);
                robot.moveBackward(nudgeBackCm);
                robot.stopDrive();
                pause(250);

                double nudgeForwardCm = 10.0; // undoes the nudge back
                log.add("Nudge: forward %.0fcm", nudgeForwardCm);
                robot.moveForward(nudgeForwardCm);
                robot.stopDrive();
                pause(250);

                fireShooter();
            } else {
                log.add("Code NOT seen in %.0fs - skip shot", APRILTAG_WAIT_SECONDS);
            }

            log.add("Shooter off");
            robot.stopShooter();

            log.add("Pollen feeder resting");
            robot.releasePollenFeeder();

            ui.setHeader("secondaryparking: parking");
            double parkBackwardCm = 60.0;
            log.add("Park: backward %.0fcm", parkBackwardCm);
            robot.moveBackward(parkBackwardCm);
            robot.stopDrive();
            pause(250);

            double parkLeftCm = 180.0;
            log.add("Park: left %.0fcm", parkLeftCm);
            robot.moveLeft(parkLeftCm);
            robot.stopDrive();

            log.add("Done");
            ui.setHeader("secondaryparking: done");
            pause(500);
        }

        vision.close();
    }

    /** Opens the feeder gate and runs the intake group for SHOOT_DURATION_SECONDS to fire. */
    private void fireShooter() {
        if (robot.isNectarGatePresent()) {
            robot.openNectarGate();
            pause(RobotHardware.NECTAR_GATE_OPEN_DURATION_MS);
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
        robot.stopIntake();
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
