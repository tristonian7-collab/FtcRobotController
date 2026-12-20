package org.firstinspires.ftc.teamcode.telemetry.dashboard;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.telemetry.TelemetryView;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * A {@link Telemetry} that records lines instead of sending them, so any Driver Hub
 * {@link TelemetryView} can be mirrored on the laptop dashboard with exactly the same text.
 * Only addData / addLine are recorded; everything else is a no-op.
 */
final class CapturingTelemetry implements Telemetry {

    private final List<Map<String, String>> lines = new ArrayList<>();

    /** Renders {@code view} and returns its lines as [{k: caption, v: value}, ...]. */
    static List<Map<String, String>> capture(TelemetryView view) {
        CapturingTelemetry t = new CapturingTelemetry();
        try {
            view.render(t);
        } catch (Throwable e) {
            t.add("error", String.valueOf(e.getMessage()));
        }
        return t.lines;
    }

    private void add(String caption, String value) {
        Map<String, String> line = new LinkedHashMap<>();
        line.put("k", caption == null ? "" : caption);
        line.put("v", value == null ? "" : value);
        lines.add(line);
    }

    @Override
    public Item addData(String caption, String format, Object... args) {
        String value;
        try {
            value = args == null || args.length == 0 ? format : String.format(Locale.US, format, args);
        } catch (Exception e) {
            value = format;
        }
        add(caption, value);
        return null;
    }

    @Override
    public Item addData(String caption, Object value) {
        add(caption, String.valueOf(value));
        return null;
    }

    @Override
    public <T> Item addData(String caption, Func<T> valueProducer) {
        add(caption, String.valueOf(valueProducer.value()));
        return null;
    }

    @Override
    public <T> Item addData(String caption, String format, Func<T> valueProducer) {
        return addData(caption, format, valueProducer.value());
    }

    @Override
    public Line addLine() {
        return null;
    }

    @Override
    public Line addLine(String lineCaption) {
        add("", lineCaption);
        return null;
    }

    // ---- not used by the views: no-ops ----
    @Override public boolean removeItem(Item item) { return false; }
    @Override public void clear() { lines.clear(); }
    @Override public void clearAll() { lines.clear(); }
    @Override public Object addAction(Runnable action) { return null; }
    @Override public boolean removeAction(Object token) { return false; }
    @Override public void speak(String text) {}
    @Override public void speak(String text, String languageCode, String countryCode) {}
    @Override public boolean update() { return true; }
    @Override public boolean removeLine(Line line) { return false; }
    @Override public boolean isAutoClear() { return true; }
    @Override public void setAutoClear(boolean autoClear) {}
    @Override public int getMsTransmissionInterval() { return 0; }
    @Override public void setMsTransmissionInterval(int msTransmissionInterval) {}
    @Override public String getItemSeparator() { return " | "; }
    @Override public void setItemSeparator(String itemSeparator) {}
    @Override public String getCaptionValueSeparator() { return " : "; }
    @Override public void setCaptionValueSeparator(String captionValueSeparator) {}
    @Override public void setDisplayFormat(DisplayFormat displayFormat) {}
    @Override public Log log() { return null; }
}
