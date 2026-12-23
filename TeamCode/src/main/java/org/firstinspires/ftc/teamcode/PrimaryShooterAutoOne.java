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
 * 3. Hold at A1 for PICKUP_HOLD_MS, then jiggle (back A1_JIGGLE_CM, forward A1_JIGGLE_CM) to push
 *    the balls into the feeder.
 * 4. Leg 2: curve A1 -> B5 (66, 244) via (111, 210), turning 270 -> 90, raising the ramp while moving.
 *    Leg 3: curve B5 -> C6 (166, 325) via (147, 268), heading 90 (chained with leg 2, no stop).
 * 5. Shot 2: on arriving at C6, look for one of OUR alliance's AprilTags for up to
 *    C6_TEAM_TAG_WAIT_SECONDS. Seen: fire. Not seen: skip the rest and go straight to park (leg 6).
 * 6. Leg 4: curve C6 (166, 325) -> B6 (120, 341) via (135, 226), lowering the ramp while moving,
 *    then hold at B6 for B6_INTAKE_HOLD_MS with the intake running (flower pickup),
 *    leg 5: curve back to C6 (166, 325) via (134, 226), heading 90, raising the ramp while moving, then shot 3 (always) for
 *    SHOT_3_DURATION_SECONDS.
 * 7. Leg 6: park, curve C6 -> A5 (24, 246) via (139, 246), heading 90, raising the ramp while
 *    moving.
 * <p>
 * TIME RULE: when only PARK_RESERVE_SECONDS of the AUTO_LENGTH_SECONDS period are left, whatever
 * is running (driving, firing, waiting) is cut short and the robot goes straight to leg 6. If it
 * is not at leg 6's start (C6) it drives a straight line to A5 instead.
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
    public static final double SHOOT_DURATION_SECONDS = 2.5;

    // How long shot 3 (end of leg 5, back at C6) fires.
    public static final double SHOT_3_DURATION_SECONDS = 2.5;

    // How long to hold still at A1 (garden, ramp down) before the jiggle.
    // DO NOT just shorten the A1 stop: the balls need time to move into the feeder. 0.6 s of
    // holding + the jiggle below replaces the old 1.0 s plain hold.
    public static final long PICKUP_HOLD_MS = 600;

    // A1 jiggle after the hold: drive BACK this far (away from the wall), then FORWARD the same
    // distance, to push the balls into the feeder. Each half gets half of A1_JIGGLE_SECONDS.
    public static final double A1_JIGGLE_CM = 5.0;
    public static final double A1_JIGGLE_SECONDS = 0.5;

    // Length of the autonomous period, counted from PLAY.
    public static final double AUTO_LENGTH_SECONDS = 30.0;

    // With this much time left, drop everything and go straight to the last leg (park on A5).
    public static final double PARK_RESERVE_SECONDS = 3.0;

    // Robot counts as "at leg 6's start" (C6) if it is within this distance of it.
    public static final double AT_PARK_LEG_START_CM = 25.0;

    // Time limit per leg (seconds). If a leg is not finished by then, the robot holds where it is
    // and the auto moves on. Leg 6 (park) uses RouteRunner's default (2 s + 0.02 s per cm).
    public static final double LEG_1_TIMEOUT_S = 4.0;     // C1 -> A1
    public static final double LEGS_2_3_TIMEOUT_S = 6.5;  // A1 -> B5 -> C6 (one chained path)
    public static final double LEG_4_TIMEOUT_S = 2.0;     // C6 -> B6
    public static final double LEG_5_TIMEOUT_S = 2.0;     // B6 -> C6

    // How long to look for our alliance's AprilTag at C6 before giving up on shot 2 and parking.
    // DO NOT shorten this or move the tag check into the drive: tags are not reliably detected
    // while moving (motion blur), so the robot must be stopped at C6 while it looks. The wait
    // already ends the moment the tag is seen; the full time is only used when no tag is found.
    public static final double C6_TEAM_TAG_WAIT_SECONDS = 1.0;

    // How long to hold at B6 (ramp down, intake on) to pick up the flower before leg 5.
    // DO NOT shorten: the intake needs the full time to pull the flower in.
    public static final long B6_INTAKE_HOLD_MS = 2000;

    // Fire window for this auto: the gate opens once the pollen shooter has stayed within
    // target +/- this many RPM for RobotHardware.POLLEN_STABLE_SETTLE_MS (max wait
    // RobotHardware.POLLEN_STABLE_MAX_WAIT_MS). Other autos keep RobotHardware's own tolerance.
    public static final double FIRE_TOLERANCE_RPM = 0.5;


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

    // Started at PLAY; null during INIT.
    private ElapsedTime autoTimer = null;
    // True once the final park leg has started (the time rule no longer interrupts anything).
    private boolean parking = false;

    // Route segments (built in runOpMode, see FILE RULE).
    private Route toA1, toC6, toB6, backToC6, toA5;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        robot.attach(this);
        // Vision first (same as the other autos): maps the status light and shows the alliance
        // color right away in INIT. Home (guide/PS) switches RED <-> BLUE in the INIT loop.
        vision.init(hardwareMap, /* enableLiveView = */ true);
        vision.setAlliance(RobotVision.Alliance.RED);

        ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        log = ui.commands();
        robot.setLoopHook(this::tick);
        ui.setHeader("primaryshooterautoone: INIT | Team: %s", vision.getAlliance());

        log.add("Waiting %.1fs before setting gates", INIT_GATE_DELAY_MS / 1000.0);
        pause(INIT_GATE_DELAY_MS);

        // Nectar gate stays closed for the whole run; shots go through the pollen gate.
        log.add("Nectar gate closed");
        robot.closeNectarGate();
        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        log.add("Ramp start (stowed + 15deg back)");
        robot.autoStartRamp();

        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // --- Route, split where the robot stops to do something ---
        // Leg 1: C1 -> A1
        toA1 = Route.start(152.0, 23.0, 270)
                .curve(18.0, 179.0, 25.0, 25.0, 270);
        // Leg 2: A1 -> B5, turning 270 -> 90; leg 3: B5 -> C6
        toC6 = Route.start(25.0, 25.0, 270)
                .curve(111.0, 210.0, 66.0, 244.0, 270, 90)
                .curve(147.0, 268.0, 166.0, 325.0, 90);
        // Leg 4: C6 -> B6. Legs 4 and 5 are driven as SEPARATE segments: chained together they
        // end (166, 325) exactly where they start (166, 325), so the follower thinks the
        // path is already finished and skips it.
        toB6 = Route.start(166.0, 325.0, 90)
                .curve(135.0, 226.0, 120.0, 341.0, 90);
        // Leg 5: B6 -> C6
        backToC6 = Route.start(120.0, 341.0, 90)
                .curve(134.0, 226.0, 166.0, 325.0, 90);
        // Leg 6: C6 -> A5 (park)
        toA5 = Route.start(166.0, 325.0, 90)
                .curve(139.0, 246.0, 24.0, 246.0, 90);

        // Builds the follower (zeroes the Pinpoint - robot must be still) and sets the start pose.
        runner = new RouteRunner(this);
        try {
            runner.init(toA1);
            runner.setLoopListener(this::tick);
            // Time rule: cut a drive short when it is time to park.
            runner.setCancelCheck(this::timeToPark);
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
            autoTimer = new ElapsedTime();
            ui.setHeader("primaryshooterautoone: RUNNING");

            runMainRoute(); // returns early when PARK_RESERVE_SECONDS are left
            park();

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

    /**
     * Everything before the last leg. Returns as soon as {@link #timeToPark()} is true; every
     * blocking step (drive, fire, pause) also stops early then.
     */
    private void runMainRoute() {
        log.add("Pollen shooter spin-up");
        robot.startPollenShooter();

        // Intake runs for the WHOLE run (on at PLAY, off at the very end).
        log.add("Intake on (whole run)");
        robot.startIntake();
        // The pollen shooter now runs at its default speed for the WHOLE run, so only shot 1 waits
        // for the initial spin-up; shots 2 and 3 open the gate right away.

        // --- Shot 1 (C1): wait for the initial spin-up ---
        ui.setHeader("primaryshooterautoone: shot 1");
        firePollenShooter(SHOOT_DURATION_SECONDS, /* waitForSpeed = */ true);
        if (timeToPark()) return;

        // --- Leg 1: C1 -> A1, ramp swings down during the drive (non-blocking) ---
        log.add("Ramp down (while moving)");
        robot.deployRamp();
        drive(toA1, "leg 1: C1 -> A1", LEG_1_TIMEOUT_S);
        if (timeToPark()) return;

        log.add("Hold %.1fs", PICKUP_HOLD_MS / 1000.0);
        pause(PICKUP_HOLD_MS);
        if (timeToPark()) return;

        // Jiggle: back then forward A1_JIGGLE_CM to push the balls into the feeder.
        jiggle(A1_JIGGLE_CM, A1_JIGGLE_SECONDS);
        if (timeToPark()) return;

        // --- Legs 2-3: A1 -> B5 -> C6, ramp swings up during the drive ---
        log.add("Ramp up (while moving)");
        robot.stowRamp();
        drive(toC6, "legs 2-3: A1 -> B5 -> C6", LEGS_2_3_TIMEOUT_S);
        if (timeToPark()) return;

        // --- Shot 2 (C6): only if our alliance's AprilTag is seen; otherwise go park right away ---
        if (!waitForTeamTag(C6_TEAM_TAG_WAIT_SECONDS)) {
            log.add("%s tag NOT seen in %.1fs - skip shot 2, park now",
                    vision.getAlliance(), C6_TEAM_TAG_WAIT_SECONDS);
            return;
        }
        log.add("%s tag SEEN - shot 2", vision.getAlliance());
        ui.setHeader("primaryshooterautoone: shot 2");
        firePollenShooter(SHOOT_DURATION_SECONDS, /* waitForSpeed = */ false);
        if (timeToPark()) return;

        // --- Leg 4: C6 -> B6, ramp swings down during the drive (non-blocking) ---
        log.add("Ramp down (while moving)");
        robot.deployRamp();
        drive(toB6, "leg 4: C6 -> B6", LEG_4_TIMEOUT_S);
        if (timeToPark()) return;

        // Hold at B6 with the intake running to pick up the flower.
        robot.startIntake();
        log.add("Intake at B6 %.1fs", B6_INTAKE_HOLD_MS / 1000.0);
        ui.setHeader("primaryshooterautoone: intake at B6");
        pause(B6_INTAKE_HOLD_MS);
        if (timeToPark()) return;

        // --- Leg 5: B6 -> C6, ramp swings up during the drive (non-blocking) ---
        log.add("Ramp up (while moving)");
        robot.stowRamp();
        drive(backToC6, "leg 5: B6 -> C6", LEG_5_TIMEOUT_S);
        if (timeToPark()) return;

        // --- Shot 3 (C6, end of leg 5) ---
        ui.setHeader("primaryshooterautoone: shot 3");
        firePollenShooter(SHOT_3_DURATION_SECONDS, /* waitForSpeed = */ false);
    }

    /**
     * Leg 6: park on A5, raising the ramp while moving. Runs normally after shot 3, or early when
     * the time rule kicks in. If the robot is not at leg 6's start (C6), it drives a straight
     * line to A5 instead of the planned curve.
     */
    private void park() {
        if (!opModeIsActive()) return;
        if (timeToPark()) {
            log.add("%.1fs left - straight to last leg", AUTO_LENGTH_SECONDS - autoTimer.seconds());
        }
        parking = true; // from here on the time rule no longer interrupts anything

        // Gate may have been left open if a shot was cut short.
        robot.releasePollenFeeder();

        ui.setHeader("primaryshooterautoone: parking");
        log.add("Ramp up (while moving)");
        robot.stowRamp();

        double[] p = runner.poseCm();
        double offStartCm = Math.hypot(p[0] - toA5.startXCm(), p[1] - toA5.startYCm());
        if (offStartCm <= AT_PARK_LEG_START_CM) {
            drive(toA5, "leg 6: C6 -> A5 (park)");
        } else {
            log.add("Not at C6 (%.0fcm off) - straight line to A5", offStartCm);
            ui.setHeader("primaryshooterautoone: park (direct)");
            routeDriving = true;
            try {
                runner.driveTo(24.0, 246.0, 90);
            } finally {
                routeDriving = false;
            }
            Follower follower = runner.follower();
            if (!follower.holding()) {
                follower.hold(follower.pose());
            }
        }
    }

    /**
     * Drives straight BACK {@code distanceCm} (opposite the way the robot faces) and then straight
     * FORWARD to where it started, keeping the heading. Built from the robot's actual pose. The
     * two moves are separate segments: one chained path ending where it starts would be skipped.
     */
    private void jiggle(double distanceCm, double totalSeconds) {
        double[] p = runner.poseCm(); // x cm, y cm, heading deg
        double h = Math.toRadians(p[2]);
        double backX = p[0] - distanceCm * Math.cos(h);
        double backY = p[1] - distanceCm * Math.sin(h);
        log.add("Jiggle %.0fcm back + forward", distanceCm);
        Route back = Route.start(p[0], p[1], p[2]).line(backX, backY, p[2]);
        drive(back, "A1 jiggle: back", totalSeconds / 2);
        if (timeToPark()) return;
        Route forward = Route.start(backX, backY, p[2]).line(p[0], p[1], p[2]);
        drive(forward, "A1 jiggle: forward", totalSeconds / 2);
    }

    /** True once only PARK_RESERVE_SECONDS are left (and the park leg has not started yet). */
    private boolean timeToPark() {
        return !parking && autoTimer != null
                && autoTimer.seconds() >= AUTO_LENGTH_SECONDS - PARK_RESERVE_SECONDS;
    }

    /** Drives one route segment with Pedro (blocking), then holds the end pose. */
    private void drive(Route segment, String name) {
        drive(segment, name, Double.NaN);
    }

    /**
     * Same as {@link #drive(Route, String)} with a fixed time limit (seconds); NaN = RouteRunner's
     * default (2 s + 0.02 s per cm). On timeout the robot holds where it is and the auto moves on.
     */
    private void drive(Route segment, String name, double timeoutS) {
        log.add("Drive %s", name);
        ui.setHeader("primaryshooterautoone: %s", name);
        routeDriving = true;
        boolean ok;
        try {
            ok = Double.isNaN(timeoutS) ? runner.run(segment) : runner.run(segment, timeoutS);
        } finally {
            routeDriving = false;
        }
        if (!ok && opModeIsActive()) {
            log.add("%s: %s", name, timeToPark() ? "cut short (time to park)" : runner.status());
        }
        Follower follower = runner.follower();
        if (!follower.holding()) {
            follower.hold(follower.pose());
        }
    }

    /**
     * Fires through the POLLEN gate: intake on, (optionally) wait for the flywheel to settle, open
     * the pollen gate, run intake + pollen shooter for {@code durationSeconds}, then close the gate. The intake is NOT stopped here - it runs for
     * the whole run. The pollen shooter is left spinning.
     */
    private void firePollenShooter(double durationSeconds, boolean waitForSpeed) {
        robot.startIntake();
        robot.startPollenShooter(); // already running all run; re-command is a no-op

        if (waitForSpeed) {
            // Initial spin-up only: hold the gate closed until the flywheel has SETTLED at target
            // speed (+/- FIRE_TOLERANCE_RPM for POLLEN_STABLE_SETTLE_MS, max POLLEN_STABLE_MAX_WAIT_MS).
            log.add("Waiting for pollen shooter %.2f +/- %.2f RPM",
                    RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM, FIRE_TOLERANCE_RPM);
            boolean stable = waitForPollenShooterStable();
            if (timeToPark()) return; // nothing fired yet, gate still closed
            if (stable) {
                log.add("Pollen shooter stable at %.2f RPM", robot.getPollenShooterRPM());
            } else if (opModeIsActive()) {
                log.add("Spin-up timeout (%.1fs), firing anyway at %.2f RPM",
                        RobotHardware.POLLEN_STABLE_MAX_WAIT_MS / 1000.0, robot.getPollenShooterRPM());
            }
        } else {
            log.add("No speed wait, firing at %.2f RPM", robot.getPollenShooterRPM());
        }

        if (robot.isPollenGatePresent()) {
            log.add("Pollen gate open");
            robot.pressPollenFeeder();
            // No separate settle pause: the gate opening time counts inside durationSeconds.
        }

        log.add("Firing %.1fs (gate open time)", durationSeconds);
        ElapsedTime fireTimer = new ElapsedTime();
        while (opModeIsActive() && !timeToPark() && fireTimer.seconds() < durationSeconds) {
            robot.startIntake();
            robot.startPollenShooter();
            ui.setHeader("primaryshooterautoone: firing %.1f / %.1fs",
                    fireTimer.seconds(), durationSeconds);
            tick();
            idle();
        }

        log.add("Pollen gate closed");
        robot.releasePollenFeeder();
        // No wait for the gate to finish closing: the servo keeps moving on its own while the
        // robot drives off to the next leg.
    }

    /**
     * Looks for one of OUR alliance's AprilTags (alliance picked in INIT) for up to
     * {@code seconds}, robot holding its pose. Returns true as soon as one is seen.
     */
    private boolean waitForTeamTag(double seconds) {
        log.add("Looking for %s tag (%.1fs)", vision.getAlliance(), seconds);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !timeToPark() && timer.seconds() < seconds) {
            ui.setHeader("primaryshooterautoone: looking for %s tag %.1f / %.1fs",
                    vision.getAlliance(), timer.seconds(), seconds);
            tick();
            if (vision.isAllianceSeen(vision.getAlliance())) {
                return true;
            }
            idle();
        }
        return false;
    }

    /**
     * Same idea as {@link RobotHardware#waitForPollenShooterStable()} (same settle time and max
     * wait), but with this auto's FIRE_TOLERANCE_RPM, and it gives up as soon as it is time to park.
     */
    private boolean waitForPollenShooterStable() {
        if (robot.getTargetPollenShooterRPM() <= 0) return false;
        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime inBandTimer = new ElapsedTime();
        boolean wasInBand = false;
        while (opModeIsActive() && !timeToPark()
                && totalTimer.milliseconds() < RobotHardware.POLLEN_STABLE_MAX_WAIT_MS) {
            boolean inBand = Math.abs(robot.getPollenShooterRPM() - robot.getTargetPollenShooterRPM())
                    <= FIRE_TOLERANCE_RPM;
            if (inBand && !wasInBand) {
                inBandTimer.reset(); // just (re)entered the band
            }
            if (inBand && inBandTimer.milliseconds() >= RobotHardware.POLLEN_STABLE_SETTLE_MS) {
                return true;
            }
            wasInBand = inBand;
            tick();
            idle();
        }
        return false;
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
        while (!isStopRequested() && !timeToPark() && timer.milliseconds() < ms) {
            tick();
            idle();
        }
    }
}
