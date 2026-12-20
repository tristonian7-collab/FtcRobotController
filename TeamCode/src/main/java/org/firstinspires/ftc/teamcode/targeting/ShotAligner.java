package org.firstinspires.ftc.teamcode.targeting;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.hardware.StatusLight;

/**
 * All shooting-spot targeting in one place, shared by TeleOp (Square held) and Autonomous:
 * <ul>
 *   <li><b>Alignment</b>: drives the robot to the closest logged shooting spot
 *       ({@link ShotSpots}) using the alliance tag group. Three proportional loops, matching the
 *       VISION view: los -&gt; forward/back, brg -&gt; turn, yaw -&gt; strafe. Each axis stops
 *       inside a fraction ({@link #TOLERANCE_SCALE}) of the GREEN tolerances so a settled robot
 *       shows GREEN.</li>
 *   <li><b>In-position detection</b>: whether the robot is currently on a logged spot, whether or
 *       not it is aligning (so a driver who gets there with the sticks also sees GREEN).</li>
 *   <li><b>Targeting light</b>: the status colors that come from targeting. They override the
 *       vision colors (WHITE / VIOLET / RED, handled by {@link RobotVision}):
 *       <ol>
 *         <li>GREEN - in shooting position.</li>
 *         <li>ORANGE - aligning (driving to a spot).</li>
 *       </ol></li>
 * </ul>
 * Motion-blur tolerance: alignment starts on the full 4-tag group; once going,
 * {@link #CONTINUE_MIN_TAGS} tags are enough, and short dropouts (up to {@link #HOLD_SECONDS})
 * coast on the last good target. GREEN uses 3 of 4 tags, hysteresis
 * ({@link #GREEN_EXIT_SCALE}) and a dropout hold ({@link #GREEN_HOLD_SECONDS}).
 * <p>
 * Usage ({@code vision.update()} must be called once per loop first):
 * <ul>
 *   <li>TeleOp: every loop call {@link #update(boolean) update(squareHeld)}; if it returns true,
 *       drive with {@link #getForward()} / {@link #getStrafe()} / {@link #getTurn()} instead of
 *       the sticks.</li>
 *   <li>Auto: call {@link #updateStatus()} every loop (e.g. in tick()) to keep GREEN live, and
 *       {@link #alignBlocking(LinearOpMode, double, Runnable)} before a shot.</li>
 * </ul>
 */
public class ShotAligner {

    // --- Alignment tuning (shared by every OpMode) ---
    // TODO(user): verify each sign on the field; flip any axis that moves AWAY from its target.
    /** Too far (los &gt; target) -&gt; physical forward = driveMecanum backward. */
    public static double DRIVE_SIGN = -1.0;
    /**
     * Camera is mounted UPSIDE DOWN, so +brg means the hive is to the robot's RIGHT. Positive
     * driveMecanum turn = clockwise = turn right. (Field: -1.0 turned the wrong way at B6.)
     */
    public static double TURN_SIGN = 1.0;
    /** Untested guess. */
    public static double STRAFE_SIGN = 1.0;
    public static double DRIVE_KP = 0.012;   // power per cm of los error
    public static double TURN_KP = 0.015;    // power per degree of bearing error
    public static double STRAFE_KP = 0.012;  // power per degree of yaw error
    public static double MIN_POWER = 0.08;   // enough to overcome mecanum roller friction
    public static double MAX_POWER = 0.35;
    /**
     * Drive to this fraction of the GREEN tolerances, so the robot settles inside the green zone
     * instead of stopping right on its edge (where noise flips the light off).
     */
    public static double TOLERANCE_SCALE = 0.6;
    /** Once positioning has started, this many tags of the group are enough to keep going. */
    public static int CONTINUE_MIN_TAGS = 3;
    /** Keep driving on the last good target for this long if the group drops out. */
    public static double HOLD_SECONDS = 0.25;

    // --- GREEN (in shooting position) ---
    /** GREEN needs at least this many of our group's 4 tags. */
    public static int GREEN_MIN_TAGS = 3;
    /** Once GREEN, it stays GREEN until a tolerance is exceeded by this factor (hysteresis). */
    public static double GREEN_EXIT_SCALE = 1.5;
    /** GREEN survives a detection dropout this long. */
    public static double GREEN_HOLD_SECONDS = 0.25;

    // --- Auto (alignBlocking) ---
    /** Give up if no full alliance group is acquired within this long. */
    public static double ACQUIRE_TIMEOUT_SECONDS = 0.5;
    /** Must stay inside the tolerances this long to count as aligned. */
    public static double SETTLE_SECONDS = 0.2;

    private final RobotHardware robot;
    private final RobotVision vision;

    // Alignment state
    private ShotSpots.Spot spot = null;          // picked once per alignment
    private RobotVision.SeenCode target = null;  // this loop's target (null = not tracking)
    private RobotVision.SeenCode lastGoodTarget = null;
    private long lastGoodNanos = 0;
    private boolean tracking = false;
    private double forward = 0.0;
    private double strafe = 0.0;
    private double turn = 0.0;

    // In-position (GREEN) state
    private ShotSpots.Spot shootingSpot = null;
    private long lastGroupSeenNanos = 0;

    public ShotAligner(RobotHardware robot, RobotVision vision) {
        this.robot = robot;
        this.vision = vision;
    }

    /**
     * TeleOp entry point, call once per loop. If {@code aligning}, runs one alignment step
     * (picks the target, computes drive outputs; does NOT drive the robot); otherwise clears the
     * alignment so the next one picks a fresh spot. Always refreshes GREEN and the light.
     *
     * @return true while a target is being tracked (drive outputs are valid).
     */
    public boolean update(boolean aligning) {
        if (aligning) {
            step();
        } else {
            clearAlignment();
        }
        updateStatus();
        return tracking;
    }

    /**
     * Refreshes in-position detection (GREEN) and pushes the targeting light status to
     * {@link RobotVision}. Call every loop in any OpMode that should show GREEN; already called
     * by {@link #update(boolean)}.
     */
    public void updateStatus() {
        updateShootingSpot();
        applyLight();
    }

    /** Clears the alignment and refreshes the light; the next alignment picks a fresh spot. */
    public void reset() {
        clearAlignment();
        applyLight();
    }

    /** True while a target is being tracked (as of the last update). */
    public boolean isTracking() {
        return tracking;
    }

    /** True if tracking and all three errors are inside the (scaled) alignment tolerances. */
    public boolean isAligned() {
        return tracking && ShotSpots.isWithin(target, spot, TOLERANCE_SCALE);
    }

    /** The spot being aligned to, or null if none picked yet. */
    public ShotSpots.Spot getSpot() {
        return spot;
    }

    /** True if the robot is on a logged shooting spot (GREEN). */
    public boolean isInShootingPosition() {
        return shootingSpot != null;
    }

    /** The logged spot the robot is currently on, or null if none. */
    public ShotSpots.Spot getShootingSpot() {
        return shootingSpot;
    }

    public double getForward() {
        return forward;
    }

    public double getStrafe() {
        return strafe;
    }

    public double getTurn() {
        return turn;
    }

    /**
     * Blocking alignment for Autonomous: drives to the closest shooting spot until settled
     * inside the tolerances for {@link #SETTLE_SECONDS}, {@code timeoutSeconds} elapses, no full
     * group is acquired within {@link #ACQUIRE_TIMEOUT_SECONDS}, or the OpMode stops. Always
     * stops the drive and drops ORANGE before returning ({@link #getSpot()} stays set for logging).
     *
     * @param loopHook run every iteration; must call {@code vision.update()} (e.g. the OpMode's
     *                 tick()). May be null if something else updates vision.
     * @return true if the robot ended aligned.
     */
    public boolean alignBlocking(LinearOpMode opMode, double timeoutSeconds, Runnable loopHook) {
        clearAlignment();
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean everTracked = false;
        boolean aligned = false;
        try {
            while (opMode.opModeIsActive() && timer.seconds() < timeoutSeconds) {
                if (loopHook != null) {
                    loopHook.run();
                }
                step();
                updateStatus();
                everTracked |= tracking;
                if (!everTracked && timer.seconds() >= ACQUIRE_TIMEOUT_SECONDS) {
                    break; // never saw a full group: give up
                }
                robot.driveMecanum(forward, strafe, turn);

                if (isAligned()) {
                    if (settleTimer.seconds() >= SETTLE_SECONDS) {
                        aligned = true;
                        break;
                    }
                } else {
                    settleTimer.reset();
                }
                opMode.idle();
            }
        } finally {
            robot.stopDrive();
            tracking = false; // keep spot so callers can still log getSpot()
            forward = strafe = turn = 0.0;
            applyLight();
        }
        return aligned;
    }

    // ---------------------------------------------------------------------------------------

    /** One alignment step: pick the target and compute the drive outputs. */
    private void step() {
        RobotVision.SeenCode seen = tracking
                ? vision.getAllianceGroup(CONTINUE_MIN_TAGS)
                : vision.getFullAllianceGroup();
        long now = System.nanoTime();
        target = null;
        if (seen != null && seen.hasPose) {
            lastGoodTarget = seen;
            lastGoodNanos = now;
            target = seen;
        } else if (tracking && lastGoodTarget != null
                && (now - lastGoodNanos) / 1e9 < HOLD_SECONDS) {
            target = lastGoodTarget; // brief dropout: coast on the last good target
        }

        tracking = target != null;
        if (!tracking) {
            forward = strafe = turn = 0.0;
            return;
        }
        if (spot == null) {
            spot = ShotSpots.closest(target);
        }
        double losError = target.lineOfSightCm - spot.losCm; // + = too far
        double brgError = target.bearingDeg - spot.brgDeg;
        double yawError = target.yawDeg - spot.yawDeg;
        forward = DRIVE_SIGN * pControl(losError, DRIVE_KP,
                ShotSpots.LOS_TOLERANCE_CM * TOLERANCE_SCALE);
        turn = TURN_SIGN * pControl(brgError, TURN_KP,
                ShotSpots.BRG_TOLERANCE_DEG * TOLERANCE_SCALE);
        strafe = STRAFE_SIGN * pControl(yawError, STRAFE_KP,
                ShotSpots.YAW_TOLERANCE_DEG * TOLERANCE_SCALE);
    }

    private void clearAlignment() {
        spot = null;
        target = null;
        lastGoodTarget = null;
        tracking = false;
        forward = strafe = turn = 0.0;
    }

    /**
     * GREEN (in shooting position), made steady so it doesn't miss a correctly aimed robot:
     * <ul>
     *   <li>{@link #GREEN_MIN_TAGS} of 4 tags is enough, not only a full group.</li>
     *   <li>once GREEN, stay GREEN until tolerances are exceeded by {@link #GREEN_EXIT_SCALE},
     *       so noise right at the tolerance edge doesn't flip it off.</li>
     *   <li>a brief detection dropout (motion blur) keeps the last spot for
     *       {@link #GREEN_HOLD_SECONDS}.</li>
     * </ul>
     */
    private void updateShootingSpot() {
        long now = System.nanoTime();
        RobotVision.SeenCode group = vision.getAllianceGroup(GREEN_MIN_TAGS);
        if (group != null && group.hasPose) {
            lastGroupSeenNanos = now;
            if (shootingSpot != null && ShotSpots.isWithin(group, shootingSpot, GREEN_EXIT_SCALE)) {
                return; // still in the same spot
            }
            shootingSpot = ShotSpots.spotAt(group);
        } else if (shootingSpot != null && (now - lastGroupSeenNanos) / 1e9 >= GREEN_HOLD_SECONDS) {
            shootingSpot = null;
        }
    }

    /** Targeting light: GREEN (in position) &gt; ORANGE (aligning) &gt; none (vision colors). */
    private void applyLight() {
        if (shootingSpot != null) {
            vision.setTargetingStatus(StatusLight.Color.GREEN,
                    "in shooting position " + shootingSpot.tile);
        } else if (tracking) {
            vision.setTargetingStatus(StatusLight.Color.ORANGE,
                    "positioning" + (spot != null ? " -> " + spot.tile : ""));
        } else {
            vision.setTargetingStatus(null, null);
        }
    }

    /** Proportional output clipped to [MIN_POWER, MAX_POWER]; 0 once |error| is within tolerance. */
    static double pControl(double error, double kp, double tolerance) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        double power = Math.max(MIN_POWER, Math.min(MAX_POWER, Math.abs(error) * kp));
        return Math.signum(error) * power;
    }
}
