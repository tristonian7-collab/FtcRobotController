package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

import java.util.Locale;

/**
 * Autonomous OpMode named "primaryshooterauto".
 * Logic:
 * 1. Spin up the shooter, hold the gate closed until FEEDER_SERVO_BOTTOM_WAIT_MS, open it.
 * 2. Feed for 10 seconds (or until a code is seen).
 * 3. Park, then nudge the gate up and back down.
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 */
@Autonomous(name = "primaryshooterauto", group = "StarterBot")
public class PrimaryShooterAuto extends LinearOpMode {

    // --- Adjustable Constants ---
    // AprilTag Tracking Constants (currently unused; kept for future auto-aim)
    public static final double DESIRED_DISTANCE = 12.0;
    public static final double SPEED_GAIN = 0.03;       // Proportional gain for speed
    public static final double TURN_GAIN = 0.02;        // Proportional gain for steering

    // How long the gate is held closed before opening (also used as an INIT delay so the gate
    // does not snap closed the instant the OpMode is INIT'd).
    public static final long FEEDER_SERVO_BOTTOM_WAIT_MS = 2000;

    public static final double FEED_DURATION_SECONDS = 6.0;
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private final ElapsedTime runtime = new ElapsedTime();
    private RobotTelemetry ui;
    private CommandLog log;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("primaryshooterauto: INIT");

        // Wait before commanding the gate at all, so it does not snap closed on INIT.
        log.add("Waiting %.1fs before closing gate", FEEDER_SERVO_BOTTOM_WAIT_MS / 1000.0);
        pause(FEEDER_SERVO_BOTTOM_WAIT_MS);

        log.add("Gate closed");
        robot.closeNectarGate();

        vision.init(hardwareMap, /* enableLiveView = */ true);
        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // INIT loop: keep telemetry live and the D-pad view toggle responsive before PLAY.
        while (!isStarted() && !isStopRequested()) {
            tick();
            idle();
        }
        runtime.reset();

        if (opModeIsActive()) {
            ui.setHeader("primaryshooterauto: RUNNING");

            log.add("Shooter spin-up");
            robot.startShooter();

//            robot.moveBackward(2.0);
            robot.stopDrive();

            // Gate stays closed until FEEDER_SERVO_BOTTOM_WAIT_MS has elapsed since start.
            long remainingBottomWaitMs = FEEDER_SERVO_BOTTOM_WAIT_MS - (long) runtime.milliseconds();
            log.add("Waiting for gate hold");
            if (remainingBottomWaitMs > 0) {
                pause(remainingBottomWaitMs);
            }

            if (robot.isNectarGatePresent()) {
                log.add("Gate open");
                robot.openNectarGate();
                pause(RobotHardware.NECTAR_GATE_OPEN_DURATION_MS);
            }

            log.add("Intake on");
            robot.startIntake();

            log.add("Feeding %.0fs", FEED_DURATION_SECONDS);
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < FEED_DURATION_SECONDS) {
                robot.startIntake();
                robot.startShooter();
                ui.setHeader("primaryshooterauto: feeding %.1f / %.1fs", timer.seconds(), FEED_DURATION_SECONDS);
                tick();

                // Driving is disabled during the shoot loop - robot stays put.
                robot.stopDrive();
                if (vision.isCodeSeen()) {
                    log.add("Code SEEN: %s - halt", describe(vision.getPrimary()));
                    break;
                }
                idle();
            }

            robot.stopDrive();
            log.add("Intake off");
            robot.stopIntake();

            log.add("Shooter off");
            robot.stopShooter();
            pause(500);

            ui.setHeader("primaryshooterauto: parking");
            log.add("Park: right 130cm");
            robot.moveRight(130.0);
            robot.stopDrive();
            pause(250);

            log.add("Park: backward 220cm");
            robot.moveBackward(220.0);
            robot.stopDrive();
            pause(250);

            log.add("Park: right 115cm");
            robot.moveRight(115.0);
            robot.stopDrive();
            pause(500);

            if (robot.isNectarGatePresent()) {
                log.add("Gate nudge up %.0fdeg", RobotHardware.NECTAR_GATE_NUDGE_DEGREES);
                robot.nudgeNectarGateUp();
                pause(RobotHardware.NECTAR_GATE_NUDGE_DURATION_MS);

                log.add("Gate nudge down");
                robot.restoreNectarGate();
                pause(RobotHardware.NECTAR_GATE_NUDGE_DURATION_MS);
            }

            log.add("Done");
            ui.setHeader("primaryshooterauto: done");
            ui.update();
        }

        vision.close();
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

    private static String describe(RobotVision.SeenCode code) {
        if (code == null) return "?";
        if (!code.isCluster) return code.name;
        return String.format(Locale.US, "%d-%d %s %d/%d",
                code.firstId, code.lastId, code.name, code.tagsSeen, code.tagsTotal);
    }
}
