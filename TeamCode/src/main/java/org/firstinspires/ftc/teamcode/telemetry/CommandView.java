package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.Locale;

/** COMMANDS view: a fixed-capacity rolling log of the last executed commands, newest first. */
public class CommandView implements TelemetryView {

    public static final int MAX_ENTRIES = 10;

    private static final class Entry {
        final int number;
        final double seconds;
        final String message;

        Entry(int number, double seconds, String message) {
            this.number = number;
            this.seconds = seconds;
            this.message = message;
        }
    }

    private final ArrayDeque<Entry> entries = new ArrayDeque<>(MAX_ENTRIES);
    private final ElapsedTime clock = new ElapsedTime();
    private int count = 0;

    /** Records a command, e.g. {@code log.add("Move %.0fcm left", 20.0)}. Evicts the oldest. */
    public void add(String format, Object... args) {
        String message = args.length == 0 ? format : String.format(Locale.US, format, args);
        if (entries.size() >= MAX_ENTRIES) {
            entries.removeFirst();
        }
        entries.addLast(new Entry(++count, clock.seconds(), message));
    }

    public void clear() {
        entries.clear();
    }

    /** Renders newest-first: {@code "  3  12.41s  Move 20cm left"}. */
    @Override
    public void render(Telemetry telemetry) {
        telemetry.addLine(String.format(Locale.US, "Last %d commands (newest first)", MAX_ENTRIES));
        if (entries.isEmpty()) {
            telemetry.addLine("(none yet)");
            return;
        }
        Iterator<Entry> it = entries.descendingIterator();
        while (it.hasNext()) {
            Entry e = it.next();
            telemetry.addLine(String.format(Locale.US, "%3d  %6.2fs  %s", e.number, e.seconds, e.message));
        }
    }
}
