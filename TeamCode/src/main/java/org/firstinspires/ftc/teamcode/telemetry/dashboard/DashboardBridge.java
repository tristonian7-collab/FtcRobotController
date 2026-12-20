package org.firstinspires.ftc.teamcode.telemetry.dashboard;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.function.BiConsumer;

/**
 * Java side of the team Panels plugin: robot -> laptop feeds and laptop -> robot commands.
 * <p>
 * Feeds ({@link #publish}) go to every open dashboard tab. The latest value of each feed is kept,
 * so a tab opened later still gets it. Rate-limited per feed so loops can call it every cycle.
 * <p>
 * Commands from the widgets arrive on the socket thread and are queued; OpModes poll them with
 * {@link #pollCommand()} on their own thread (nothing ever drives the robot from the socket
 * thread). Stop is also a flag ({@link #isStopRequested()}) so a running route sees it at once.
 */
public final class DashboardBridge {

    // ---- feed types (must match plugin.js) ----
    /** Field pose {x, y, h (cm, cm, deg), src}. */
    public static final String FEED_POSE = "pose";
    /** Route Player state {state, text, leg, error}. */
    public static final String FEED_ROUTE = "routeStatus";
    /** Driver Hub view mirrors {name: [{k, v}, ...]}. */
    public static final String FEED_VIEWS = "views";

    // ---- command types (must match plugin.js) ----
    public static final String CMD_PLAY = "play";
    public static final String CMD_STOP = "stop";
    public static final String CMD_SET_POSE = "setPose";

    /** A command from the dashboard. {@code json} is the raw JSON text sent by the widget. */
    public static final class Command {
        public final String type;
        public final String json;

        Command(String type, String json) {
            this.type = type;
            this.json = json;
        }
    }

    private static volatile BiConsumer<String, Object> sender;
    private static final Map<String, Object> latest = new ConcurrentHashMap<>();
    private static final Map<String, Long> lastSentNanos = new ConcurrentHashMap<>();
    private static final ConcurrentLinkedQueue<Command> inbox = new ConcurrentLinkedQueue<>();
    private static volatile boolean stopRequested = false;

    private DashboardBridge() {}

    /** Called by {@link Plugin} when Panels registers it. */
    static void attach(BiConsumer<String, Object> send) {
        sender = send;
    }

    /** True once Panels has loaded the plugin (dashboard on and plugin assets packaged). */
    public static boolean isAttached() {
        return sender != null;
    }

    /** Latest value of every feed, for a newly connected tab. */
    static Map<String, Object> snapshot() {
        return new LinkedHashMap<>(latest);
    }

    /** Sends a feed now. {@code data}: Maps / Lists / Strings / numbers (no NaN, use null). */
    public static void publish(String type, Object data) {
        latest.put(type, data);
        lastSentNanos.put(type, System.nanoTime());
        BiConsumer<String, Object> s = sender;
        if (s == null || !LaptopDashboard.ENABLED) {
            return;
        }
        try {
            s.accept(type, data);
        } catch (Throwable ignored) {
            // A dashboard problem must never stop the OpMode.
        }
    }

    /**
     * Sends a feed at most once per {@code minPeriodMs}. Returns true if it was due (the caller
     * can skip building the data when false by checking {@link #isDue} first).
     */
    public static boolean publishThrottled(String type, Object data, long minPeriodMs) {
        if (!isDue(type, minPeriodMs)) {
            return false;
        }
        publish(type, data);
        return true;
    }

    /** True when feed {@code type} has not been sent for {@code minPeriodMs}. */
    public static boolean isDue(String type, long minPeriodMs) {
        Long last = lastSentNanos.get(type);
        return last == null || (System.nanoTime() - last) / 1_000_000L >= minPeriodMs;
    }

    // ------------------------------------------------------------------ commands

    /** Called by {@link Plugin} on the socket thread. */
    static void onMessage(String type, String json) {
        if (type == null) {
            return;
        }
        if (CMD_STOP.equals(type)) {
            stopRequested = true;
        } else if (CMD_PLAY.equals(type)) {
            stopRequested = false;
        }
        inbox.add(new Command(type, json));
    }

    /** Next queued command, or null. */
    public static Command pollCommand() {
        return inbox.poll();
    }

    /** Drops queued commands and the stop flag (call at OpMode INIT). */
    public static void clearCommands() {
        inbox.clear();
        stopRequested = false;
    }

    public static boolean isStopRequested() {
        return stopRequested;
    }

    public static void clearStop() {
        stopRequested = false;
    }

    // ------------------------------------------------------------------ helpers

    /** {x, y, h, src} pose feed value; NaN values become null. */
    public static Map<String, Object> pose(double xCm, double yCm, double headingDeg, String source) {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("x", num(xCm));
        m.put("y", num(yCm));
        m.put("h", num(headingDeg));
        m.put("src", source);
        m.put("t", System.currentTimeMillis());
        return m;
    }

    /** NaN / infinity -> null (Panels' JSON would otherwise contain NaN, which browsers reject). */
    public static Double num(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? null : v;
    }
}
