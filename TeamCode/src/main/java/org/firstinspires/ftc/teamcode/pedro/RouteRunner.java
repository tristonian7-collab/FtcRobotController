package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Drives a {@link Route} with Pedro Pathing, inside a LinearOpMode.
 * <pre>
 * RouteRunner runner = new RouteRunner(this);
 * runner.init(route);          // during INIT, robot still: builds the follower, sets the start pose
 * waitForStart();
 * runner.run(route);           // blocks until the route is done (or the OpMode stops)
 * </pre>
 * Consecutive legs are chained into one smooth path. The chain is split where an action sits
 * between legs, and where the next leg starts facing a different way than the previous one ended:
 * there the robot first turns in place (like the route planner shows).
 * <p>
 * Pedro owns the Pinpoint while a route runs: do NOT call {@code robot.updateOdometry()} in the
 * same OpMode (two readers fight over the I2C device and its resets).
 * <p>
 * Optional hooks (used by the laptop dashboard's Route Player): {@link #setCancelCheck} stops a
 * route early (the robot then holds where it is), {@link #setLoopListener} runs every loop.
 */
public class RouteRunner {

    /** Heading jumps bigger than this between legs become a turn in place. */
    public static double TURN_IN_PLACE_MIN_DEG = 3.0;
    /** A turn in place is done when the heading is within this. */
    public static double TURN_TOLERANCE_DEG = 2.0;
    public static double TURN_TIMEOUT_S = 2.5;
    /** Time allowed per chained path: base + per cm of path. */
    public static double PATH_TIMEOUT_BASE_S = 2.0;
    public static double PATH_TIMEOUT_PER_CM_S = 0.02;

    private final LinearOpMode op;
    private Follower follower;
    private String status = "not started";
    private int currentLeg = 0;
    private BooleanSupplier cancelCheck = () -> false;
    private Runnable loopListener = null;
    private boolean cancelled = false;
    /** Fixed time limit per chained path for the current run; NaN = use the length formula. */
    private double pathTimeoutOverrideS = Double.NaN;

    public RouteRunner(LinearOpMode op) {
        this.op = op;
    }

    /** Uses an already built follower (e.g. one with a speed-capped drivetrain). */
    public RouteRunner(LinearOpMode op, Follower follower) {
        this.op = op;
        this.follower = follower;
    }

    /** When this returns true, the route stops at once and the robot holds where it is. */
    public RouteRunner setCancelCheck(BooleanSupplier cancel) {
        this.cancelCheck = cancel != null ? cancel : () -> false;
        return this;
    }

    /** Called once per control loop while driving (after the follower update). */
    public RouteRunner setLoopListener(Runnable listener) {
        this.loopListener = listener;
        return this;
    }

    /** True if the last run / driveTo was stopped by the cancel check. */
    public boolean wasCancelled() {
        return cancelled;
    }

    /** Leg being driven (1-based), 0 when not on a leg. */
    public int currentLeg() {
        return currentLeg;
    }

    /** OpMode running and not cancelled. Latches the cancel so every loop exits. */
    private boolean active() {
        if (!op.opModeIsActive()) return false;
        if (!cancelled && cancelCheck.getAsBoolean()) {
            cancelled = true;
            status = "stopped from dashboard";
            if (follower != null) follower.hold(follower.pose());
        }
        return !cancelled;
    }

    /** Builds the follower (zeroes the Pinpoint; robot must be still) and sets the start pose. */
    public void init(Route route) {
        if (follower == null) {
            follower = Constants.createFollower(op.hardwareMap);
        }
        follower.setPose(route.startPose());
        follower.update();
        status = "ready at start";
    }

    public Follower follower() {
        return follower;
    }

    /**
     * Same as {@link #run(Route)}, but every chained path in this route gets a fixed time limit of
     * {@code pathTimeoutS} seconds instead of PATH_TIMEOUT_BASE_S + PATH_TIMEOUT_PER_CM_S * length.
     */
    public boolean run(Route route, double pathTimeoutS) {
        pathTimeoutOverrideS = pathTimeoutS;
        try {
            return run(route);
        } finally {
            pathTimeoutOverrideS = Double.NaN;
        }
    }

    /**
     * Runs the whole route. Returns true if every step finished, false if the OpMode stopped or a
     * step timed out (the route continues after a timeout).
     */
    public boolean run(Route route) {
        if (follower == null) init(route);
        cancelled = false;
        boolean allOk = true;
        double headingDeg = route.startHeadingDeg();
        List<Route.Leg> chain = new ArrayList<>();
        List<Route.Step> steps = route.steps();
        int legNo = 0;

        for (int i = 0; i < steps.size() && active(); i++) {
            Route.Step step = steps.get(i);
            if (step instanceof Route.Leg) {
                Route.Leg leg = (Route.Leg) step;
                legNo++;
                double startDeg = leg.startHeadingDeg();
                if (Math.abs(Route.wrapDeg(startDeg - headingDeg)) > TURN_IN_PLACE_MIN_DEG) {
                    allOk &= followChain(chain, legNo - chain.size());
                    chain.clear();
                    allOk &= turnInPlace(leg.sx, leg.sy, headingDeg, startDeg, legNo);
                }
                chain.add(leg);
                headingDeg = leg.endHeadingDeg();
            } else {
                allOk &= followChain(chain, legNo - chain.size() + 1);
                chain.clear();
                allOk &= runAction((Route.ActionStep) step);
            }
        }
        allOk &= followChain(chain, legNo - chain.size() + 1);
        currentLeg = 0;
        if (cancelled) {
            status = "stopped from dashboard";
        } else {
            status = op.opModeIsActive() ? (allOk ? "route done" : "route done (with timeouts)") : "stopped";
        }
        report();
        return allOk && active();
    }

    /**
     * Drives in a straight line from the current pose to (x, y), turning to {@code headingDeg}
     * along the way, then settles the heading. Used to get to a route's start pose.
     * Returns false on timeout, OpMode stop or cancel.
     */
    public boolean driveTo(double xCm, double yCm, double headingDeg) {
        cancelled = false;
        currentLeg = 0;
        if (!active()) return false;
        Pose now = follower.pose();
        double fromDeg = Math.toDegrees(now.heading());
        double distCm = Math.hypot(xCm - now.x() * Route.CM_PER_INCH, yCm - now.y() * Route.CM_PER_INCH);
        boolean ok = true;
        if (distCm > 1.0) {
            Path path = Paths.line(now, Route.inchesPose(xCm, yCm, headingDeg));
            path = path.heading((curve, t) -> Math.toRadians(fromDeg + Route.wrapDeg(headingDeg - fromDeg) * t));
            ok = followPath(path, "to start", distCm);
        }
        if (ok && active()) {
            ok = turnInPlace(xCm, yCm, Math.toDegrees(follower.pose().heading()), headingDeg, 1);
        }
        return ok && active();
    }

    // ------------------------------------------------------------------ pieces

    private boolean followChain(List<Route.Leg> legs, int firstLegNo) {
        if (legs.isEmpty() || !active()) return true;
        Path[] parts = new Path[legs.size()];
        double lengthCm = 0;
        for (int k = 0; k < legs.size(); k++) {
            parts[k] = legs.get(k).toPedroPath();
            lengthCm += legs.get(k).lengthCm();
        }
        Path path = parts.length == 1 ? parts[0] : Paths.path(parts);
        int lastLegNo = firstLegNo + legs.size() - 1;
        String name = firstLegNo == lastLegNo ? "leg " + firstLegNo : "legs " + firstLegNo + "-" + lastLegNo;
        currentLeg = firstLegNo;
        return followPath(path, name, lengthCm);
    }

    private boolean followPath(Path path, String name, double lengthCm) {
        follower.follow(path);
        double timeout = Double.isNaN(pathTimeoutOverrideS)
                ? PATH_TIMEOUT_BASE_S + PATH_TIMEOUT_PER_CM_S * lengthCm
                : pathTimeoutOverrideS;
        ElapsedTime timer = new ElapsedTime();
        while (active() && follower.following()) {
            follower.update();
            status = String.format(Locale.US, "driving %s (%.0f%%)", name, 100 * follower.completion());
            report();
            if (timer.seconds() > timeout) {
                status = name + " TIMED OUT";
                holdHere();
                return false;
            }
        }
        return true;
    }

    private boolean turnInPlace(double xCm, double yCm, double fromDeg, double toDeg, int legNo) {
        if (!active()) return true;
        currentLeg = legNo;
        follower.hold(Route.inchesPose(xCm, yCm, toDeg));
        ElapsedTime timer = new ElapsedTime();
        while (active()) {
            follower.update();
            double err = Route.wrapDeg(Math.toDegrees(follower.pose().heading()) - toDeg);
            status = String.format(Locale.US, "turning %.0f -> %.0f deg before leg %d (err %+.1f)",
                    fromDeg, toDeg, legNo, err);
            report();
            if (Math.abs(err) < TURN_TOLERANCE_DEG) return true;
            if (timer.seconds() > TURN_TIMEOUT_S) {
                status = "turn before leg " + legNo + " TIMED OUT";
                return false;
            }
        }
        return true;
    }

    private boolean runAction(Route.ActionStep step) {
        if (!active()) return true;
        holdHere();
        ElapsedTime timer = new ElapsedTime();
        while (active()) {
            follower.update();
            status = "action: " + step.name;
            report();
            if (step.action.step()) return true;
            if (timer.seconds() > step.timeoutS) {
                status = "action " + step.name + " TIMED OUT";
                return false;
            }
        }
        return true;
    }

    /** Keeps updating the follower (holding the end pose) for {@code seconds}. */
    public void holdFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (op.opModeIsActive() && timer.seconds() < seconds) {
            follower.update();
            report();
        }
    }

    private void holdHere() {
        if (!follower.holding()) {
            follower.hold(follower.pose());
        }
    }

    // ------------------------------------------------------------------ readouts

    /** Current pose in planner units: {x cm, y cm, heading deg 0..360}. */
    public double[] poseCm() {
        Pose p = follower.pose();
        return new double[]{p.x() * Route.CM_PER_INCH, p.y() * Route.CM_PER_INCH,
                (Math.toDegrees(p.heading()) % 360 + 360) % 360};
    }

    public String status() {
        return status;
    }

    private void report() {
        double[] p = poseCm();
        op.telemetry.addData("Route", status);
        op.telemetry.addData("Pose", String.format(Locale.US, "x %.1f | y %.1f cm | hdg %.0f deg",
                p[0], p[1], p[2]));
        op.telemetry.update();
        if (loopListener != null) {
            loopListener.run();
        }
    }
}
