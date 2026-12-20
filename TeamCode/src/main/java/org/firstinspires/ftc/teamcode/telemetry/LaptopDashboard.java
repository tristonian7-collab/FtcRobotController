package org.firstinspires.ftc.teamcode.telemetry;

import com.bylazar.panels.Panels;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Laptop capture: streams robot values to the Panels (FTControl) web dashboard for graphing.
 * <p>
 * Laptop: join the Control Hub Wi-Fi, open {@code http://192.168.43.1:8001}, add the Graph
 * widget (and Configurables for live tuning of {@code RobotHardware}, e.g. shooter PIDF).
 * <p>
 * Everything about laptop capture lives here. {@link RobotTelemetry} is the only caller: it calls
 * {@link #init} once and {@link #capture()} from its own {@code update()}. This never touches the
 * Driver Hub.
 * <p>
 * Competition: set {@link #ENABLED} to false. That stops the Panels web server and turns
 * {@link #capture()} into a no-op (no extra motor reads, no network traffic).
 */
public final class LaptopDashboard {

    /**
     * Master switch. true = Panels server on and values streamed to the laptop.
     * false = Panels server stopped, capture does nothing (saves CPU; use for matches).
     */
    public static final boolean ENABLED = true;

    /** Minimum time between captures. Limits extra motor reads + network sends per second. */
    public static final long CAPTURE_PERIOD_MS = 20;

    /** Shared do-nothing instance used when {@link #ENABLED} is false. */
    private static final LaptopDashboard DISABLED = new LaptopDashboard(null, null);

    private final TelemetryManager panels;
    private final RobotHardware robot;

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
    }
}
