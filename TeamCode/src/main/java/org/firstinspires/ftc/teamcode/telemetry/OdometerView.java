package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.FieldLocator;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.Locale;

/**
 * ODOMETER view (odometry only, no camera): which tile the robot is on, its field position
 * (A1 outer corner = 0,0), and the raw odometry behind it.
 * <p>
 * Tile / Field need a {@link FieldLocator} with a start tile (see DetectorTest). Without one
 * (locator == null) they show "--", and this view polls the Pinpoint itself so the raw Odo line
 * stays live in OpModes that never call {@code robot.updateOdometry()}.
 */
public class OdometerView implements TelemetryView {

    private final FieldLocator locator;
    private final RobotHardware robot;

    /** locator may be null (no start tile: raw odometry only); robot may be null. */
    public OdometerView(FieldLocator locator, RobotHardware robot) {
        this.locator = locator;
        this.robot = robot;
    }

    @Override
    public void render(Telemetry telemetry) {
        if (locator == null) {
            // Nobody else updates the odometry in this OpMode; only polled while this view is shown.
            if (robot != null) {
                robot.updateOdometry();
            }
            telemetry.addData("Tile", "-- (no start tile set)");
            telemetry.addData("Field", "--");
        } else {
            telemetry.addData("Tile", describeTile(locator));
            if (Double.isNaN(locator.getXCm())) {
                telemetry.addData("Field", "--");
            } else {
                telemetry.addData("Field", "x %.0f | y %.0f cm | facing %+.0f deg",
                        locator.getXCm(), locator.getYCm(), locator.getFacingDeg());
            }
        }
        telemetry.addData("Odo", describeOdometry());
        double heading = robot != null ? robot.getHeadingDeg() : Double.NaN;
        telemetry.addData("IMU", Double.isNaN(heading) ? "--"
                : String.format(Locale.US, "%+.1f deg", heading));
    }

    /** Raw Pinpoint reading since INIT (fwd / left / heading) - use it to check pod directions. */
    private String describeOdometry() {
        if (robot == null || !robot.isOdometryPresent()) {
            return "NOT FOUND (config \"" + RobotHardware.ODOMETRY_NAME + "\")";
        }
        return String.format(Locale.US, "fwd %+.0f | left %+.0f cm | hdg %+.0f | %s",
                robot.getOdometryXCm(), robot.getOdometryYCm(), robot.getOdometryHeadingDeg(),
                robot.getOdometryStatus());
    }

    /** "A1", "C1 (start, odometry not ready)", "-- (no odometry)", plus drift warnings. */
    public static String describeTile(FieldLocator locator) {
        switch (locator.getStatus()) {
            case NO_ODOMETRY:
                return "-- (no odometry)";
            case NOT_STARTED:
                return "-- (no start set)";
            default:
                break;
        }
        String tile = locator.getTile();
        if (tile == null) {
            return "--";
        }
        StringBuilder text = new StringBuilder(tile);
        if (locator.getStatus() == FieldLocator.Status.WAITING) {
            text.append(" (start, odometry not ready)");
        } else if (locator.isOffField()) {
            text.append(" (off field?)");
        } else if (FieldLocator.isUnderHive(tile)) {
            text.append(" (under hive?)");
        }
        return text.toString();
    }
}
