package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * A multi-leg route, described exactly like the route planner (route-planner.html):
 * <ul>
 *   <li>Positions in CM from the A1 corner: +x toward the blue side (columns A..F),
 *       +y toward the far wall (rows 1..6). Field = 365.75 cm.</li>
 *   <li>Headings in DEGREES, 0 = facing +x (toward blue), counter-clockwise positive
 *       (90 = far wall, 180 = red wall, 270 / -90 = audience).
 *       Note: FieldLocator's "facing" is this heading minus 90.</li>
 *   <li>Each leg starts where the previous one ended. A leg is a straight line or a curve with one
 *       control point (quadratic Bezier).</li>
 *   <li>Heading per leg: hold one heading, turn from one heading to another (shortest way,
 *       finished by {@code turnDoneByT} along the leg, 1 = at the end), or face along the path.</li>
 *   <li>If a leg starts facing a different way than the previous leg ended, the robot turns in
 *       place first (as the planner draws it).</li>
 * </ul>
 * Example (planner preset "Route part 1: C1 -> A1"):
 * <pre>
 * Route route = Route.start(152.4, 22.9, 90)
 *         .line(152.4, 91.4, 90)
 *         .line(35, 91.4, 90)
 *         .line(35, 22.9, 90, 270, 0.7);
 * </pre>
 * Run it with {@link RouteRunner}. Actions (shoot, wait, ...) can be placed between legs with
 * {@link #then}; the robot holds its position while they run.
 */
public final class Route {

    public static final double FIELD_CM = 365.75;
    public static final double CM_PER_INCH = 2.54;

    // ------------------------------------------------------------------ steps

    /** Something to do between legs. Called once per loop until it returns true. */
    public interface Action {
        boolean step();

        /** Runs once, finishes immediately. */
        static Action once(Runnable r) {
            return () -> { r.run(); return true; };
        }

        /** Waits (robot holding position). */
        static Action waitSeconds(double seconds) {
            return new Action() {
                long endNs = -1;
                @Override public boolean step() {
                    if (endNs < 0) endNs = System.nanoTime() + (long) (seconds * 1e9);
                    return System.nanoTime() >= endNs;
                }
            };
        }

        /** Finishes when the condition becomes true. */
        static Action until(BooleanSupplier done) {
            return done::getAsBoolean;
        }
    }

    /** One step of the route: either a {@link Leg} or an action. */
    public interface Step {}

    public static final class ActionStep implements Step {
        public final String name;
        public final Action action;
        public final double timeoutS;

        ActionStep(String name, Action action, double timeoutS) {
            this.name = name;
            this.action = action;
            this.timeoutS = timeoutS;
        }
    }

    /** A line or curve leg, cm / degrees (planner frame). */
    public static final class Leg implements Step {
        public final double sx, sy;           // start (= previous end)
        public final double cx, cy;           // control point, NaN for a line
        public final double ex, ey;           // end
        public final boolean facePath;        // "Face along path" (tangent)
        public final double fromDeg, toDeg;   // "Set facing" headings (ignored when facePath)
        public final double turnDoneByT;      // 0.1 .. 1

        Leg(double sx, double sy, double cx, double cy, double ex, double ey,
            boolean facePath, double fromDeg, double toDeg, double turnDoneByT) {
            this.sx = sx; this.sy = sy; this.cx = cx; this.cy = cy; this.ex = ex; this.ey = ey;
            this.facePath = facePath;
            this.fromDeg = fromDeg;
            this.toDeg = toDeg;
            this.turnDoneByT = Math.max(0.05, Math.min(1.0, turnDoneByT));
        }

        public boolean isCurve() { return !Double.isNaN(cx); }

        /** Heading (deg) at the start of the leg. */
        public double startHeadingDeg() { return headingAtDeg(0); }

        /** Heading (deg) at the end of the leg. */
        public double endHeadingDeg() { return headingAtDeg(1); }

        /** Heading (deg) at parameter t (0..1), same formula as the planner. */
        public double headingAtDeg(double t) {
            if (facePath) {
                // Derivative of the quadratic Bezier (or line) at t.
                double qx = isCurve() ? cx : (sx + ex) / 2, qy = isCurve() ? cy : (sy + ey) / 2;
                double ax = sx + (qx - sx) * t, ay = sy + (qy - sy) * t;
                double bx = qx + (ex - qx) * t, by = qy + (ey - qy) * t;
                double dx = bx - ax, dy = by - ay;
                return Math.hypot(dx, dy) < 1e-6 ? 0 : Math.toDegrees(Math.atan2(dy, dx));
            }
            return fromDeg + wrapDeg(toDeg - fromDeg) * Math.min(1.0, t / turnDoneByT);
        }

        /** Length in cm (sampled). */
        public double lengthCm() {
            if (!isCurve()) return Math.hypot(ex - sx, ey - sy);
            double len = 0, px = sx, py = sy;
            for (int i = 1; i <= 40; i++) {
                double t = i / 40.0, u = 1 - t;
                double x = u * u * sx + 2 * u * t * cx + t * t * ex;
                double y = u * u * sy + 2 * u * t * cy + t * t * ey;
                len += Math.hypot(x - px, y - py);
                px = x; py = y;
            }
            return len;
        }

        /** The Pedro path for this leg (inches / radians). */
        public Path toPedroPath() {
            Path path = isCurve()
                    ? Paths.curve(inches(sx, sy), inches(cx, cy), inches(ex, ey))
                    : Paths.line(inches(sx, sy), inches(ex, ey));
            if (facePath) {
                return path.tangent();
            }
            return path.heading((curve, t) -> Math.toRadians(headingAtDeg(t)));
        }

        Leg rotated180() {
            return new Leg(FIELD_CM - sx, FIELD_CM - sy,
                    isCurve() ? FIELD_CM - cx : Double.NaN, isCurve() ? FIELD_CM - cy : Double.NaN,
                    FIELD_CM - ex, FIELD_CM - ey,
                    facePath, fromDeg + 180, toDeg + 180, turnDoneByT);
        }
    }

    // ------------------------------------------------------------------ route

    private final double startX, startY, startHeadingDeg;
    private final List<Step> steps = new ArrayList<>();
    private double endX, endY;

    private Route(double x, double y, double headingDeg) {
        startX = x; startY = y; startHeadingDeg = headingDeg;
        endX = x; endY = y;
    }

    /** Start pose: where the robot is placed, cm / degrees. */
    public static Route start(double xCm, double yCm, double headingDeg) {
        return new Route(xCm, yCm, headingDeg);
    }

    // --- lines ---

    /** Straight line, holding {@code headingDeg}. */
    public Route line(double xCm, double yCm, double headingDeg) {
        return line(xCm, yCm, headingDeg, headingDeg, 1.0);
    }

    /** Straight line, turning from {@code fromDeg} to {@code toDeg} (shortest way) by the end. */
    public Route line(double xCm, double yCm, double fromDeg, double toDeg) {
        return line(xCm, yCm, fromDeg, toDeg, 1.0);
    }

    /** Straight line, turn finished at {@code turnDoneByT} (0.1..1) of the leg. */
    public Route line(double xCm, double yCm, double fromDeg, double toDeg, double turnDoneByT) {
        return add(new Leg(endX, endY, Double.NaN, Double.NaN, xCm, yCm, false, fromDeg, toDeg, turnDoneByT));
    }

    /** Straight line, robot faces along the path. */
    public Route lineFacingPath(double xCm, double yCm) {
        return add(new Leg(endX, endY, Double.NaN, Double.NaN, xCm, yCm, true, 0, 0, 1));
    }

    // --- curves (one control point) ---

    /** Curve through control point (cx, cy), holding {@code headingDeg}. */
    public Route curve(double cxCm, double cyCm, double xCm, double yCm, double headingDeg) {
        return curve(cxCm, cyCm, xCm, yCm, headingDeg, headingDeg, 1.0);
    }

    /** Curve, turning from {@code fromDeg} to {@code toDeg} by the end. */
    public Route curve(double cxCm, double cyCm, double xCm, double yCm, double fromDeg, double toDeg) {
        return curve(cxCm, cyCm, xCm, yCm, fromDeg, toDeg, 1.0);
    }

    /** Curve, turn finished at {@code turnDoneByT} (0.1..1) of the leg. */
    public Route curve(double cxCm, double cyCm, double xCm, double yCm,
                       double fromDeg, double toDeg, double turnDoneByT) {
        return add(new Leg(endX, endY, cxCm, cyCm, xCm, yCm, false, fromDeg, toDeg, turnDoneByT));
    }

    /** Curve, robot faces along the path. */
    public Route curveFacingPath(double cxCm, double cyCm, double xCm, double yCm) {
        return add(new Leg(endX, endY, cxCm, cyCm, xCm, yCm, true, 0, 0, 1));
    }

    // --- actions ---

    /** Runs {@code action} here (robot holds position), giving up after 10 s. */
    public Route then(String name, Action action) {
        return then(name, action, 10.0);
    }

    public Route then(String name, Action action, double timeoutS) {
        steps.add(new ActionStep(name, action, timeoutS));
        return this;
    }

    public Route waitSeconds(double seconds) {
        return then("wait " + seconds + " s", Action.waitSeconds(seconds), seconds + 1);
    }

    /**
     * The same route for the other alliance: the field is point-symmetric (rotated 180 degrees
     * about its centre), so x -> 365.75 - x, y -> 365.75 - y, heading -> heading + 180.
     */
    public Route rotatedForOtherAlliance() {
        Route r = new Route(FIELD_CM - startX, FIELD_CM - startY, startHeadingDeg + 180);
        for (Step s : steps) {
            r.steps.add(s instanceof Leg ? ((Leg) s).rotated180() : s);
        }
        r.endX = FIELD_CM - endX;
        r.endY = FIELD_CM - endY;
        return r;
    }

    private Route add(Leg leg) {
        steps.add(leg);
        endX = leg.ex;
        endY = leg.ey;
        return this;
    }

    // --- accessors ---

    public double startXCm() { return startX; }
    public double startYCm() { return startY; }
    public double startHeadingDeg() { return startHeadingDeg; }
    public List<Step> steps() { return Collections.unmodifiableList(steps); }

    /** Start pose for Pedro (inches / radians). */
    public Pose startPose() {
        return inchesPose(startX, startY, startHeadingDeg);
    }

    // ------------------------------------------------------------------ units

    /** cm -> Pedro position (inches). */
    public static Pose inches(double xCm, double yCm) {
        return new Pose(xCm / CM_PER_INCH, yCm / CM_PER_INCH);
    }

    /** cm / degrees -> Pedro pose (inches / radians). */
    public static Pose inchesPose(double xCm, double yCm, double headingDeg) {
        return new Pose(xCm / CM_PER_INCH, yCm / CM_PER_INCH, Math.toRadians(headingDeg));
    }

    /** Wraps to (-180, 180]; exactly 180 maps to -180 like the planner. */
    public static double wrapDeg(double d) {
        return ((d % 360) + 540) % 360 - 180;
    }
}
