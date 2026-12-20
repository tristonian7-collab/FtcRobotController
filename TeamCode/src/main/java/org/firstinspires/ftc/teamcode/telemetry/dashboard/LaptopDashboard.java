package org.firstinspires.ftc.teamcode.telemetry.dashboard;

import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;
import org.firstinspires.ftc.teamcode.telemetry.TelemetryView;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Laptop dashboard entry point: the Panels (FTControl) web dashboard and the team's own widgets.
 * <p>
 * Laptop: join the Control Hub Wi-Fi, open {@code http://192.168.43.1:8001} and add widgets:
 * <ul>
 *   <li>Panels' own: Graph (values below), Configurables (live tuning of {@code RobotHardware}).</li>
 *   <li>"Team Dashboard" (this package): Route Planner, State, Vision, Odometer, Controller,
 *       Commands. The view widgets mirror the Driver Hub views; the Route Planner drives the robot
 *       while {@link RoutePlayerOpMode} runs.</li>
 * </ul>
 * Everything about the laptop dashboard lives in this package. {@link RobotTelemetry} calls
 * {@link #init}, registers its views with {@link #addView}, and calls {@link #capture()} from its
 * own {@code update()}. This never touches the Driver Hub.
 * <p>
 * Competition: set {@link #ENABLED} to false. That stops the Panels web server, disables the team
 * plugin and turns {@link #capture()} into a no-op (no extra reads, no network traffic).
 */
public final class LaptopDashboard {

    /**
     * Master switch. true = Panels server on, team plugin loaded, values streamed to the laptop.
     * false = Panels server stopped, capture does nothing (saves CPU; use for matches).
     */
    public static final boolean ENABLED = true;

    /** Minimum time between Graph captures. Limits extra motor reads + network sends per second. */
    public static final long CAPTURE_PERIOD_MS = 20;

    /** Minimum time between view-mirror sends (the views can read hardware, keep it slow). */
    public static final long VIEWS_PERIOD_MS = 200;

    /** Shared do-nothing instance used when {@link #ENABLED} is false. */
    private static final LaptopDashboard DISABLED = new LaptopDashboard(null, null);

    private final TelemetryManager panels;
    private final RobotHardware robot;
    private final Map<String, TelemetryView> views = new LinkedHashMap<>();

    private long lastCaptureNanos = 0;
    private long lastLoopNanos = 0;
    private double loopMs = 0;

    private LaptopDashboard(TelemetryManager panels, RobotHardware robot) {
        this.panels = panels;
        this.robot = robot;
    }

    /**
     * Turns the Panels server on/off to match {@link #ENABLED} and returns the capture object.
     * Never throws: if Panels is not available the result simply does nothing.
     *
     * @param robot may be null (no shooter values are captured then)
     */
    public static LaptopDashboard init(RobotHardware robot) {
        try {
            if (!ENABLED) {
                Panels.INSTANCE.disable(); // stops the web server + socket (no-op if already off)
                return DISABLED;
            }
            Panels.INSTANCE.enable(); // no-op if already on
            return new LaptopDashboard(PanelsTelemetry.INSTANCE.getTelemetry(), robot);
        } catch (Throwable t) {
            return DISABLED;
        }
    }

    /** True when values are being streamed to the laptop. */
    public boolean isActive() {
        return panels != null;
    }

    /**
     * Mirrors a Driver Hub view on the dashboard: the team widget with the same {@code name}
     * (State, Vision, Odometer, Controller, Commands) shows its lines. Null views are ignored.
     */
    public LaptopDashboard addView(String name, TelemetryView view) {
        if (panels != null && view != null) {
            views.put(name, view);
        }
        return this;
    }

    /** Call once per loop. Sends at most once per {@link #CAPTURE_PERIOD_MS}. */
    public void capture() {
        if (panels == null) {
            return;
        }
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1e6;
        }
        lastLoopNanos = now;
        if ((now - lastCaptureNanos) / 1_000_000L < CAPTURE_PERIOD_MS) {
            return;
        }
        lastCaptureNanos = now;

        // Numeric addData lines are what the Panels Graph widget plots.
        if (robot != null) {
            panels.addData("NectarTarget", robot.getTargetNectarShooterRPM());
            panels.addData("NectarActual", robot.getNectarShooterRPM());
            panels.addData("PollenTarget", robot.getTargetPollenShooterRPM());
            panels.addData("PollenActual", robot.getPollenShooterRPM());
        }
        panels.addData("LoopMs", loopMs);
        panels.update(); // Panels only; the Driver Hub stays owned by RobotTelemetry

        publishViews();
    }

    /** Sends the registered Driver Hub views to the team widgets (throttled). */
    private void publishViews() {
        if (views.isEmpty() || !DashboardBridge.isDue(DashboardBridge.FEED_VIEWS, VIEWS_PERIOD_MS)) {
            return;
        }
        Map<String, List<Map<String, String>>> data = new LinkedHashMap<>();
        for (Map.Entry<String, TelemetryView> e : views.entrySet()) {
            data.put(e.getKey(), CapturingTelemetry.capture(e.getValue()));
        }
        DashboardBridge.publish(DashboardBridge.FEED_VIEWS, data);
    }
}
