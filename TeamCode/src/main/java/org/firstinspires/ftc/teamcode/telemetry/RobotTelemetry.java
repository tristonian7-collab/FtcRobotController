package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.dashboard.LaptopDashboard;

import java.util.EnumMap;
import java.util.Locale;
import java.util.Map;

/**
 * Owns the Driver Hub: which view is active, the D-pad Right/Left view cycling, and the single
 * {@code telemetry.update()} call. OpModes call {@link #update()} every loop instead of
 * touching telemetry directly.
 * <p>
 * D-pad Right cycles forward STATE -> VISION -> ODOMETER -> STATE;
 * D-pad Left cycles backward. (R1 is reserved for the intake in TeleOp.)
 * <p>
 * The {@link CommandView} still records commands (see {@link #commands()}) but is not shown as a
 * view; {@link ControllerView} is not wired in. Bind either back with {@link #bind} if needed.
 * <p>
 * Laptop capture (Panels dashboard) is owned by {@link LaptopDashboard}; turn it on/off with
 * {@link LaptopDashboard#ENABLED}. All views (plus the controller and the command log) are also
 * mirrored to the team dashboard widgets, live, whichever view the Driver Hub shows.
 */
public class RobotTelemetry {

    public enum Mode { STATE, VISION, ODOMETER }

    private static final Mode[] MODES = Mode.values();

    private final Telemetry telemetry;
    private final Gamepad gamepad;
    private final CommandView commandLog = new CommandView();
    private final Map<Mode, TelemetryView> views = new EnumMap<>(Mode.class);
    private final LaptopDashboard laptop;

    private Mode mode = Mode.STATE;
    private boolean lastDpadRight = false;
    private boolean lastDpadLeft = false;
    private String header = null;

    /** Builds and wires all views in one call. robot and vision may be null. */
    public RobotTelemetry(Telemetry telemetry, Gamepad gamepad,
                          RobotHardware robot, RobotVision vision) {
        this.telemetry = telemetry;
        this.gamepad = gamepad;
        this.laptop = LaptopDashboard.init(robot);
        if (robot != null) {
            views.put(Mode.STATE, new StateView(robot));
        }
        if (vision != null) {
            views.put(Mode.VISION, new VisionView(vision, robot));
        }
        if (robot != null) {
            // No start tile by default: raw odometry only. OpModes with a FieldLocator bind their own.
            views.put(Mode.ODOMETER, new OdometerView(null, robot));
        }

        // Laptop widgets. Looked up at capture time so bind() overrides are mirrored too.
        laptop.addView("State", t -> renderMode(Mode.STATE, t))
                .addView("Vision", t -> renderMode(Mode.VISION, t))
                .addView("Odometer", t -> renderMode(Mode.ODOMETER, t))
                .addView("Controller", new ControllerView(gamepad))
                .addView("Commands", commandLog);
    }

    private void renderMode(Mode m, Telemetry t) {
        TelemetryView view = views.get(m);
        if (view != null) {
            view.render(t);
        } else {
            t.addLine(m + ": not available in this OpMode");
        }
    }

    /** The command log (still recorded, not currently shown as a view). */
    public CommandView commands() {
        return commandLog;
    }

    public Mode getMode() {
        return mode;
    }

    public RobotTelemetry setMode(Mode mode) {
        this.mode = mode;
        return this;
    }

    /** Escape hatch for an OpMode-specific view override. */
    public RobotTelemetry bind(Mode mode, TelemetryView view) {
        views.put(mode, view);
        return this;
    }

    /**
     * Sets a line shown above the active view (e.g. "Status: Firing"). It stays until changed;
     * pass null to clear.
     */
    public void setHeader(String format, Object... args) {
        if (format == null) {
            header = null;
        } else {
            header = args.length == 0 ? format : String.format(Locale.US, format, args);
        }
    }

    /** Polls D-pad Right/Left to cycle the view, renders the active view, calls telemetry.update(). */
    public void update() {
        pollToggle();

        Mode next = MODES[(mode.ordinal() + 1) % MODES.length];
        telemetry.addLine(String.format(Locale.US, "[D-pad R/L] View %d/%d: %s (next: %s)",
                mode.ordinal() + 1, MODES.length, mode, next));
        if (header != null) {
            telemetry.addLine(header);
        }

        TelemetryView view = views.get(mode);
        if (view != null) {
            view.render(telemetry);
        } else {
            telemetry.addLine(mode + ": not available in this OpMode");
        }
        telemetry.update();
        laptop.capture();
    }

    private void pollToggle() {
        if (gamepad == null) {
            return;
        }
        boolean right = gamepad.dpad_right;
        boolean left = gamepad.dpad_left;
        if (right && !lastDpadRight) {
            mode = MODES[(mode.ordinal() + 1) % MODES.length];
        }
        if (left && !lastDpadLeft) {
            mode = MODES[(mode.ordinal() + MODES.length - 1) % MODES.length];
        }
        lastDpadRight = right;
        lastDpadLeft = left;
    }
}
