package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotHardware;
import org.firstinspires.ftc.teamcode.RobotVision;

import java.util.EnumMap;
import java.util.Locale;
import java.util.Map;

/**
 * Owns the Driver Hub: which view is active, the R1/L1 view cycling, and the single
 * {@code telemetry.update()} call. OpModes call {@link #update()} every loop instead of
 * touching telemetry directly.
 * <p>
 * R1 (right bumper) cycles forward STATE -> COMMANDS -> CONTROLLER -> VISION -> STATE;
 * L1 (left bumper) cycles backward.
 */
public class RobotTelemetry {

    public enum Mode { STATE, COMMANDS, CONTROLLER, VISION }

    private static final Mode[] MODES = Mode.values();

    private final Telemetry telemetry;
    private final Gamepad gamepad;
    private final CommandLog commandLog = new CommandLog();
    private final Map<Mode, TelemetryView> views = new EnumMap<>(Mode.class);

    private Mode mode = Mode.STATE;
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;
    private String header = null;

    /** Builds and wires all four views in one call. robot and vision may be null. */
    public RobotTelemetry(Telemetry telemetry, Gamepad gamepad,
                          RobotHardware robot, RobotVision vision) {
        this.telemetry = telemetry;
        this.gamepad = gamepad;
        if (robot != null) {
            views.put(Mode.STATE, new StateTelemetry(robot));
        }
        views.put(Mode.COMMANDS, commandLog);
        if (gamepad != null) {
            views.put(Mode.CONTROLLER, new ControllerView(gamepad));
        }
        if (vision != null) {
            views.put(Mode.VISION, new VisionTelemetry(vision));
        }
    }

    /** The command log backing the COMMANDS view. */
    public CommandLog commands() {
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

    /** Polls R1/L1 to cycle the view, renders the active view, calls telemetry.update(). */
    public void update() {
        pollToggle();

        Mode next = MODES[(mode.ordinal() + 1) % MODES.length];
        telemetry.addLine(String.format(Locale.US, "[R1/L1] View %d/%d: %s (next: %s)",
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
    }

    private void pollToggle() {
        if (gamepad == null) {
            return;
        }
        boolean r1 = gamepad.right_bumper;
        boolean l1 = gamepad.left_bumper;
        if (r1 && !lastRightBumper) {
            mode = MODES[(mode.ordinal() + 1) % MODES.length];
        }
        if (l1 && !lastLeftBumper) {
            mode = MODES[(mode.ordinal() + MODES.length - 1) % MODES.length];
        }
        lastRightBumper = r1;
        lastLeftBumper = l1;
    }
}
