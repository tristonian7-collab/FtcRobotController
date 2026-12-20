package org.firstinspires.ftc.teamcode.telemetry.dashboard;

import org.firstinspires.ftc.teamcode.pedro.Route;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

/**
 * Turns the Route Planner widget's route (same shape as route-planner.html) into a
 * {@link Route}:
 * <pre>
 * {"start":[x,y], "h0":deg,
 *  "legs":[{"type":"line"|"curve", "c":[x,y]|null, "e":[x,y],
 *           "mode":"set"|"tangent", "hs":deg, "he":deg, "te":0.1..1}, ...]}
 * </pre>
 * cm from the A1 corner, degrees (0 = +x, counter-clockwise). Points are clamped to the field.
 */
public final class RouteJson {

    public static final int MAX_LEGS = 10;

    private RouteJson() {}

    /** Parsed route, or throws IllegalArgumentException with a message for the dashboard. */
    public static Route parse(JSONObject o) {
        try {
            JSONArray start = o.getJSONArray("start");
            Route route = Route.start(clampXY(start.getDouble(0)), clampXY(start.getDouble(1)),
                    finite(o.getDouble("h0")));
            JSONArray legs = o.getJSONArray("legs");
            if (legs.length() == 0) throw new IllegalArgumentException("route has no legs");
            if (legs.length() > MAX_LEGS) throw new IllegalArgumentException("more than " + MAX_LEGS + " legs");
            for (int i = 0; i < legs.length(); i++) {
                JSONObject l = legs.getJSONObject(i);
                JSONArray e = l.getJSONArray("e");
                double ex = clampXY(e.getDouble(0)), ey = clampXY(e.getDouble(1));
                boolean curve = "curve".equals(l.optString("type")) && l.optJSONArray("c") != null;
                boolean tangent = "tangent".equals(l.optString("mode"));
                double hs = finite(l.optDouble("hs", 0));
                double he = finite(l.optDouble("he", hs));
                double te = l.optDouble("te", 1.0);
                if (Double.isNaN(te)) te = 1.0;
                if (curve) {
                    JSONArray c = l.getJSONArray("c");
                    double cx = clampXY(c.getDouble(0)), cy = clampXY(c.getDouble(1));
                    route = tangent ? route.curveFacingPath(cx, cy, ex, ey)
                            : route.curve(cx, cy, ex, ey, hs, he, te);
                } else {
                    route = tangent ? route.lineFacingPath(ex, ey) : route.line(ex, ey, hs, he, te);
                }
            }
            return route;
        } catch (JSONException e) {
            throw new IllegalArgumentException("bad route: " + e.getMessage());
        }
    }

    public static Route parse(String json) {
        try {
            return parse(new JSONObject(json));
        } catch (JSONException e) {
            throw new IllegalArgumentException("bad route: " + e.getMessage());
        }
    }

    private static double clampXY(double v) {
        return Math.max(0, Math.min(Route.FIELD_CM, finite(v)));
    }

    private static double finite(double v) {
        if (Double.isNaN(v) || Double.isInfinite(v)) throw new IllegalArgumentException("bad number in route");
        return v;
    }
}
