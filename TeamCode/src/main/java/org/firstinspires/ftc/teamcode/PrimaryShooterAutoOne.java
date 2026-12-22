package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.pedro.Route;
import org.firstinspires.ftc.teamcode.pedro.RouteRunner;
import org.firstinspires.ftc.teamcode.telemetry.CommandView;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Autonomous OpMode named "primaryshooterautoone".
 * <p>
 * Driven with Pedro Pathing ({@link Route} / {@link RouteRunner}). Positions are cm from the A1
 * corner (+x toward columns B..F, +y toward the far wall), headings in degrees (90 = facing the
 * far wall, 270 = facing the audience). See pedro/ROUTES.md.
 * <p>
 * Start: C1 at (152, 23), heading 270 (facing the audience).
 * <p>
 * Path:
 * 1. Ramp UP during INIT. On PLAY, spin up the pollen shooter, then shoot (C1).
 * 2. Leg 1: curve C1 -> A1 (via 18, 179), heading 270, lowering the ramp while moving.
 * 3. Hold at A1 for PICKUP_HOLD_MS.
 * 4. Leg 2: curve A1 -> B5 (66, 244) via (111, 210), turning 270 -> 90, raising the ramp while moving.
 *    Leg 3: curve B5 -> C6 (161, 339) via (147, 268), heading 90 (chained with leg 2, no stop).
 * 5. At C6 watch for an AprilTag for up to C6_APRILTAG_WAIT_SECONDS; shoot only if one is seen.
 * 6. Leg 4: curve C6 -> B6 (120, 341) via (135, 226), lowering the ramp while moving,
 *    leg 5: line back to C6 (161, 341), heading 90, then shot 3 (always) for
 *    SHOT_3_DURATION_SECONDS.
 * 7. Leg 6: park, curve C6 -> A5 (24, 246) via (139, 246), heading 90, raising the ramp while
 *    moving.
 * <p>
 * GATE RULE: Autonomous only ever shoots through the POLLEN gate. The nectar gate is TeleOp-only
 * and stays closed for the whole run.
 * <p>
 * ODOMETRY RULE: Pedro owns the Pinpoint. Do NOT call {@code robot.updateOdometry()} here, and
 * do not use RobotHardware's blocking move/turn helpers.
 * <p>
 * All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left cycle the views at any time.
 * <p>
 * FILE RULE: Path coordinates are NOT declared as constants at the top of this file. Each leg's
 * points live right next to the code that drives it, so the path can be read (and tuned)
 * top-to-bottom in one place.
 */
@Autonomous(name = "primaryshooterautoone", group = "StarterBot")
public class PrimaryShooterAutoOne extends LinearOpMode {

    // --- Adjustable Constants ---
    // INIT delay before commanding the gates, so they do not snap the instant INIT is pressed.
    public static final long INIT_GATE_DELAY_MS = 2000;

    // How long to run the intake + pollen shooter with the pollen gate open, per shot.
    public static final double SHOOT_DURATION_SECONDS = 3.0;

    // How long shot 3 (end of leg 5, back at C6) fires.
    public static final double SHOT_3_DURATION_SECONDS = 4.0;

    // How long to hold still at A1 (ramp down) before heading to C6.
    public static final long PICKUP_HOLD_MS = 250; // was 1000: it dragged at A1 too long

    // How long to watch for an AprilTag at C6 before skipping the 2nd shot.
    public static final double C6_APRILTAG_WAIT_SECONDS = 0.5;

    // NOTE: Path coordinates are intentionally NOT defined here - see FILE RULE above.
    // ----------------------------

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();
    private RobotTelemetry ui;
    private CommandView log;
    private RouteRunner runner;

    // True while runner.run() is driving (it updates the follower itself). Otherwise tick()
    // keeps the follower updated so the robot holds its pose during shots / waits.
    private boolean routeDriving = false;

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

        // --- Route, split where the robot stops to do something ---
        // Leg 1: C1 -> A1
        Route toA1 = Route.start(152.0, 23.0, 270)
                .curve(18.0, 179.0, 25.0, 25.0, 270);
        // Leg 2: A1 -> B5, turning 270 -> 90; leg 3: B5 -> C6
        Route toC6 = Route.start(25.0, 25.0, 270)
                .curve(111.0, 210.0, 66.0, 244.0, 270, 90)
                .curve(147.0, 268.0, 161.0, 339.0, 90);
        // Leg 4: C6 -> B6. Legs 4 and 5 are driven as SEPARATE segments: chained together they
        // end (161, 341) almost exactly where they start (161, 339), so the follower thinks the
        // path is already finished and skips it.
        Route toB6 = Route.start(161.0, 339.0, 90)
                .curve(135.0, 226.0, 120.0, 341.0, 90);
        // Leg 5: B6 -> C6
        Route backToC6 = Route.start(120.0, 341.0, 90)
                .line(161.0, 341.0, 90);
        // Leg 6: C6 -> A5 (park)
        Route toA5 = Route.start(161.0, 341.0, 90)
                .curve(139.0, 246.0, 24.0, 246.0, 90);

        // Builds the follower (zeroes the Pinpoint - robot must be still) and sets the start pose.
        runner = new RouteRunner(this);
        try {
            runner.init(toA1);
            runner.setLoopListener(this::tick);
        } catch (IllegalStateException e) {
            // Most likely Foresight not tuned yet (see pedro/Constants.java).
            log.add("CANNOT RUN: %s", e.getMessage());
            runner = null;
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
            ui.setHeader("primaryshooterautoone: INIT | Team: %s (Home to switch)%s",
                    vision.getAlliance(), runner == null ? " | ROUTE NOT READY" : "");
            tick();
            idle();
        }
        vision.start(); // locks the alliance; light switches to the RUN rules

        if (opModeIsActive() && runner != null) {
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

            // --- Leg 1: C1 -> A1, ramp swings down during the drive (non-blocking) ---
            log.add("Ramp down (while moving)");
            robot.deployRamp();
            drive(toA1, "leg 1: C1 -> A1");

            log.add("Hold %.1fs", PICKUP_HOLD_MS / 1000.0);
            pause(PICKUP_HOLD_MS);

            // --- Legs 2-3: A1 -> B5 -> C6, ramp swings up during the drive ---
            log.add("Ramp up (while moving)");
            robot.stowRamp();
            drive(toC6, "legs 2-3: A1 -> B5 -> C6");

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

            // --- Leg 4: C6 -> B6, ramp swings down during the drive (non-blocking) ---
            log.add("Ramp down (while moving)");
            robot.deployRamp();
            drive(toB6, "leg 4: C6 -> B6");

            // --- Leg 5: B6 -> C6 ---
            drive(backToC6, "leg 5: B6 -> C6");

            // --- Shot 3 (C6, end of leg 5) ---
            ui.setHeader("primaryshooterautoone: shot 3");
            firePollenShooter(SHOT_3_DURATION_SECONDS);

            // --- Leg 6: park on A5 ---
            ui.setHeader("primaryshooterautoone: parking");
            log.add("Ramp up (while moving)");
            robot.stowRamp();
            drive(toA5, "leg 6: C6 -> A5 (park)");

            // Flywheel and intake run for the WHOLE run; stop both only at the very end.
            log.add("Intake off");
            robot.stopIntake();
            log.add("Pollen shooter off");
            robot.stopPollenShooter();

            log.add("Done");
            ui.setHeader("primaryshooterautoone: done");
            // Keep holding the park pose until the period ends.
            pause(30_000);
        }

        vision.close();
    }

    /** Drives one route segment with Pedro (blocking), then holds the end pose. */
    private void drive(Route segment, String name) {
        log.add("Drive %s", name);
        ui.setHeader("primaryshooterautoone: %s", name);
        routeDriving = true;
        boolean ok;
        try {
            ok = runner.run(segment);
        } finally {
            routeDriving = false;
        }
        if (!ok && opModeIsActive()) {
            log.add("%s: %s", name, runner.status());
        }
        Follower follower = runner.follower();
        if (!follower.holding()) {
            follower.hold(follower.pose());
        }
    }

    /**
     * Fires through the POLLEN gate: intake on, open the pollen gate, run intake + pollen shooter
     * for SHOOT_DURATION_SECONDS, then close the gate. The intake is NOT stopped here - it runs for
     * the whole run. The pollen shooter is left spinning.
     */
    private void firePollenShooter() {
        firePollenShooter(SHOOT_DURATION_SECONDS);
    }

    /** Same as {@link #firePollenShooter()}, firing for {@code durationSeconds}. */
    private void firePollenShooter(double durationSeconds) {
        robot.startIntake();

        // Speed based (not time based): hold the gate closed until the flywheel has SETTLED at
        // target speed (default +/- POLLEN_STABLE_TOLERANCE_RPM for POLLEN_STABLE_SETTLE_MS).
        robot.startPollenShooter();
        log.add("Waiting for pollen shooter %.2f +/- %.2f RPM",
                RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM, RobotHardware.POLLEN_STABLE_TOLERANCE_RPM);
        if (robot.waitForPollenShooterStable()) {
            log.add("Pollen shooter stable at %.2f RPM", robot.getPollenShooterRPM());
        } else if (opModeIsActive()) {
            log.add("Spin-up timeout (%.1fs), firing anyway at %.2f RPM",
                    RobotHardware.POLLEN_STABLE_MAX_WAIT_MS / 1000.0, robot.getPollenShooterRPM());
        }

        if (robot.isPollenGatePresent()) {
            log.add("Pollen gate open");
            robot.pressPollenFeeder();
            pause(500);
        }

        log.add("Firing %.1fs", durationSeconds);
        ElapsedTime fireTimer = new ElapsedTime();
        while (opModeIsActive() && fireTimer.seconds() < durationSeconds) {
            robot.startIntake();
            robot.startPollenShooter();
            ui.setHeader("primaryshooterautoone: firing %.1f / %.1fs",
                    fireTimer.seconds(), durationSeconds);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        pause(250); // let the gate finish closing
    }

    /**
     * One loop's worth of non-blocking housekeeping: keep the follower holding its pose (when not
     * already driven by the RouteRunner, and only after PLAY), refresh vision, render the Driver Hub.
     */
    private void tick() {
        if (!routeDriving && runner != null && runner.follower() != null && opModeIsActive()) {
            runner.follower().update();
        }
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
