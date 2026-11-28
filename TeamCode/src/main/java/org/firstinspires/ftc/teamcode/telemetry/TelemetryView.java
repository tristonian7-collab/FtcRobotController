package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** One swappable Driver Hub view. Renders its lines into telemetry; never calls update(). */
@FunctionalInterface
public interface TelemetryView {
    void render(Telemetry telemetry);
}
