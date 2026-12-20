package org.firstinspires.ftc.teamcode.targeting;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;

/**
 * Drives the robot to the closest logged shooting spot ({@link ShotSpots}) using the full
 * alliance tag group. Shared by TeleOp (Square held) and Autonomous.
 * <p>
 * Three proportional loops on the alliance group, matching the VISION view:
 * los -&gt; forward/back, brg -&gt; turn, yaw -&gt; strafe. Each axis stops inside a fraction
 * ({@link #TOLERANCE_SCALE}) of the GREEN tolerances so a settled robot shows GREEN.
 * <p>
 * Motion-blur tolerance: starting needs the full 4-tag group; once going, {@link #CONTINUE_MIN_TAGS}
 * tags are enough, and short dropouts (up to {@link #HOLD_SECONDS}) coast on the last good target.
 * <p>
 * Usage:
 * <ul>
 *   <li>TeleOp: every loop call {@link #update()}; if it returns true, drive with
 *       {@link #getForward()} / {@link #getStrafe()} / {@link #getTurn()} instead of the sticks.
 *       Call {@link #reset()} when the button is released.</li>
 *   <li>Auto: {@link #alignBlocking(LinearOpMode, double, Runnable)}.</li>
 * </ul>
 * {@code vision.update()} must be called once per loop by the caller (or the loop hook).
 */
public class ShotAligner {

    // --- Tuning (shared by every OpMode) ---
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

    // --- Auto (alignBlocking) ---
    /** Give up if no full alliance group is acquired within this long. */
    public static double ACQUIRE_TIMEOUT_SECONDS = 0.5;
    /** Must stay inside the tolerances this long to count as aligned. */
    public static double SETTLE_SECONDS = 0.2;

    private final RobotHardware robot;
    private final RobotVision vision;

    private ShotSpots.Spot spot = null;          // picked once per alignment
    private RobotVision.SeenCode target = null;  // this loop's target (null = not tracking)
    private RobotVision.SeenCode lastGoodTarget = null;
    private long lastGoodNanos = 0;
    private boolean tracking = false;
    private double forward = 0.0;
    private double strafe = 0.0;
    private double turn = 0.0;

    public ShotAligner(RobotHardware robot, RobotVision vision) {
        this.robot = robot;
        this.vision = vision;
    }

    /**
     * One control step. Picks the target from the latest vision frame, and (if there is one)
     * computes the drive outputs. Does NOT drive the robot.
     *
     * @return true while a target is being tracked (outputs are valid).
     */
    public boolean update() {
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
            return false;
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
        return true;
    }

    /** Clears all state; the next {@link #update()} picks a fresh spot from a full group. */
    public void reset() {
        spot = null;
        target = null;
        lastGoodTarget = null;
        tracking = false;
        forward = strafe = turn = 0.0;
    }

    /** True while a target is being tracked (as of the last {@link #update()}). */
    public boolean isTracking() {
        return tracking;
    }

    /** True if tracking and all three errors are inside the (scaled) tolerances. */
    public boolean isAligned() {
        return tracking && ShotSpots.isWithin(target, spot, TOLERANCE_SCALE);
    }

    /** The spot being driven to, or null if none picked yet. */
    public ShotSpots.Spot getSpot() {
        return spot;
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
     * stops the drive and clears the positioning flag before returning.
     *
     * @param loopHook run every iteration; must call {@code vision.update()} (e.g. the OpMode's
     *                 tick()). May be null if something else updates vision.
     * @return true if the robot ended aligned.
     */
    public boolean alignBlocking(LinearOpMode opMode, double timeoutSeconds, Runnable loopHook) {
        reset();
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        boolean everTracked = false;
        boolean aligned = false;
        try {
            while (opMode.opModeIsActive() && timer.seconds() < timeoutSeconds) {
                if (loopHook != null) {
                    loopHook.run();
                }
                boolean tracked = update();
                everTracked |= tracked;
                if (!everTracked && timer.seconds() >= ACQUIRE_TIMEOUT_SECONDS) {
                    break; // never saw a full group: give up
                }
                vision.setPositioning(tracked);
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
            vision.setPositioning(false);
        }
        return aligned;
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
