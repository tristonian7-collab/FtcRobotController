package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.hardware.StatusLight;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.Locale;

/**
 * VISION view: the "shooting spot fingerprint" of the closest hive, for hand-recording the
 * spots where the robot scored.
 * <p>
 * Ground distance is deliberately not shown: in BioBuzz the camera is tilted up and the hive
 * faces the floor, so the dh-based ground math does not hold. Instead it shows three values that
 * are independent of the (unknown) camera tilt, as long as the camera mount does not move:
 * <ul>
 *   <li>los - straight-line distance to the middle of the 4 tags (cm) -> drive forward/back</li>
 *   <li>brg - bearing to the middle of the 4 tags (deg)               -> turn</li>
 *   <li>yaw - hive panel yaw relative to the camera (deg)             -> strafe</li>
 * </ul>
 * plus a sanity check: pitch should stay roughly constant on a flat floor (a jump means a bad
 * pose solve), and the IMU heading as a backup.
 */
public class VisionTelemetry implements TelemetryView {

    private final RobotVision vision;
    private final RobotHardware robot;

    /** vision may be null for an OpMode with no camera; robot may be null (no IMU heading). */
    public VisionTelemetry(RobotVision vision, RobotHardware robot) {
        this.vision = vision;
        this.robot = robot;
    }

    @Override
    public void render(Telemetry telemetry) {
        if (vision != null) {
            telemetry.addData("Light", describeLight());
        }
        if (vision == null || !vision.isCameraAvailable()) {
            telemetry.addData("Hive", "--");
            telemetry.addData("Spot", "--");
            telemetry.addData("Check", "pitch -- | heading %s", describeHeading());
            telemetry.addData("Camera", "NOT CONFIGURED");
            return;
        }

        RobotVision.SeenCode hive = vision.getBestHive();

        if (hive == null) {
            telemetry.addData("Hive", "-- (no hive in view)");
            telemetry.addData("Spot", "--");
            telemetry.addData("Check", "pitch -- | heading %s", describeHeading());
        } else {
            telemetry.addData("Hive", "%s %s  %d/%d tags",
                    hive.name, idRange(hive), hive.tagsSeen, hive.tagsTotal);
            if (!hive.hasPose) {
                telemetry.addData("Spot", "tracking pose... (hold still)");
                telemetry.addData("Check", "pitch -- | heading %s", describeHeading());
            } else {
                telemetry.addData("Spot", "los %.1f | brg %+.1f | yaw %+.1f",
                        hive.lineOfSightCm, hive.bearingDeg, hive.yawDeg);
                telemetry.addData("Check", "pitch %+.1f | heading %s",
                        hive.pitchDeg, describeHeading());
            }
        }

        VisionPortal.CameraState state = vision.getCameraState();
        telemetry.addData("Camera", state != null ? state.toString() : "NOT CONFIGURED");
    }

    private String describeLight() {
        if (!vision.isStatusLightPresent()) {
            return "NOT FOUND (config \"statusLight\")";
        }
        StatusLight.Color color = vision.getStatusLightColor();
        String reason;
        if (!vision.isStarted()) {
            reason = "INIT, alliance " + vision.getAlliance();
        } else if (vision.isInShootingPosition()) {
            reason = "in shooting position " + vision.getShootingSpot().tile;
        } else if (color == StatusLight.Color.ORANGE) {
            reason = "positioning";
        } else if (vision.isFullAllianceGroupSeen()) {
            reason = "full " + vision.getAlliance() + " group in view";
        } else if (vision.isPartialAllianceGroupSeen()) {
            RobotVision.SeenCode partial = vision.getPartialAllianceGroup();
            reason = "partial " + vision.getAlliance() + " group (" + partial.tagsSeen + "/"
                    + partial.tagsTotal + " tags)";
        } else {
            reason = "no full " + vision.getAlliance() + " group (4 tags)";
        }
        return (color != null ? color.name() : "--") + " - " + reason;
    }

    private String describeHeading() {
        double heading = robot != null ? robot.getHeadingDeg() : Double.NaN;
        return Double.isNaN(heading) ? "--" : String.format(Locale.US, "%+.1f", heading);
    }

    private static String idRange(RobotVision.SeenCode code) {
        if (code.firstId < 0) return "?";
        return code.firstId == code.lastId
                ? String.valueOf(code.firstId)
                : code.firstId + "-" + code.lastId;
    }
}
