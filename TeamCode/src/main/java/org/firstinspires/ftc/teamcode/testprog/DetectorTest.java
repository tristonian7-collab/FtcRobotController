package org.firstinspires.ftc.teamcode.testprog;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumStraferChassis;
import org.firstinspires.ftc.teamcode.hardware.FieldLocator;
import org.firstinspires.ftc.teamcode.telemetry.OdometerView;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * "detectortest": exactly {@link MecanumStraferChassis} (same controls, positioning, light and
 * views), plus it reports which field TILE the robot is on (e.g. "A1", "D4") from the ODOMETRY
 * only - see {@link FieldLocator}. Field frame: A1 outer corner = (0, 0) cm.
 * <p>
 * Where it shows:
 * <ul>
 *   <li>Header line (every view): "| Tile A1". "(start, odometry not ready)" while the Pinpoint
 *       calibrates; "(off field?)" / "(under hive?)" flag odometry drift or a setup error.</li>
 *   <li>ODOMETER view (view 3): Tile / Field (x, y, facing) / Odo (raw Pinpoint reading) /
 *       IMU heading.</li>
 * </ul>
 * Start: place the robot in the middle of {@link #START_TILE} (C1 = x 152.4, y 30.5), front facing
 * the audience wall (its right side points at column A), and keep it still during INIT (the
 * odometry zeroes then).
 */
//@TeleOp(name = "detectortest", group = "Drive")
public class DetectorTest extends MecanumStraferChassis {

    /** Where the robot is placed for INIT. Position = the centre of this tile. */
    public static final String START_TILE = "C1";
    /** Facing at the start: 0 = far wall, 90 = column A, 180 = audience wall, -90 = column F. */
    public static final double START_FACING_DEG = 180.0;

    private final FieldLocator locator = new FieldLocator();

    @Override
    protected void onUiReady(RobotTelemetry ui) {
        locator.setStart(START_TILE, START_FACING_DEG);
        ui.bind(RobotTelemetry.Mode.ODOMETER, new OdometerView(locator, robot));
        ui.setMode(RobotTelemetry.Mode.ODOMETER);
    }

    @Override
    protected void onVisionUpdated() {
        robot.updateOdometry();
        locator.update(robot);
    }

    @Override
    protected String headerExtra() {
        return " | Tile " + OdometerView.describeTile(locator);
    }
}
