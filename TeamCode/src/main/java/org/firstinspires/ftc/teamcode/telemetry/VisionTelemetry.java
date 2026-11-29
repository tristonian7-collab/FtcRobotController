package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.List;
import java.util.Locale;

/**
 * VISION view: formats {@link RobotVision} getters. "Code" = AprilTag group, "hive" = any BioBuzz
 * group (SCORING or AUDIENCE), matching the drive team's wording on the Driver Hub.
 */
public class VisionTelemetry implements TelemetryView {

    private final RobotVision vision;

    /** vision may be null for an OpMode with no camera. */
    public VisionTelemetry(RobotVision vision) {
        this.vision = vision;
    }

    @Override
    public void render(Telemetry telemetry) {
        if (vision == null || !vision.isCameraAvailable()) {
            telemetry.addData("Code Seen", "--");
            telemetry.addData("Alliance", "--");
            telemetry.addData("Code Number", "--");
            telemetry.addData("Distance to Hive", "--");
            telemetry.addData("Angle to Hive", "--");
            telemetry.addData("Camera", "NOT CONFIGURED");
            return;
        }

        List<RobotVision.SeenCode> codes = vision.getSeenCodes();
        RobotVision.SeenCode primary = vision.getPrimary();
        RobotVision.SeenCode hive = vision.getBestHive();

        // --- Summary ---
        if (primary == null) {
            telemetry.addData("Code Seen", "no");
            telemetry.addData("Alliance", "--");
            telemetry.addData("Code Number", "--");
            telemetry.addData("Distance to Hive", "--");
            telemetry.addData("Angle to Hive", "--");
        } else {
            telemetry.addData("Code Seen", "YES  (%d %s)", codes.size(), codes.size() == 1 ? "group" : "groups");
            telemetry.addData("Alliance", describeAlliance(primary.alliance));
            telemetry.addData("Code Number", describeCodeNumber(primary));

            if (hive == null) {
                telemetry.addData("Distance to Hive", "-- (no hive in view)");
                telemetry.addData("Angle to Hive", "-- (no hive in view)");
            } else if (!hive.hasPose) {
                telemetry.addData("Distance to Hive", "tracking pose... (hold still)");
                telemetry.addData("Angle to Hive", "tracking pose...");
            } else {
                if (hive.groundDistanceCm >= 0) {
                    telemetry.addData("Distance to Hive", "%.1f cm ground  (line-of-sight %.1f)",
                            hive.groundDistanceCm, hive.lineOfSightCm);
                } else {
                    telemetry.addData("Distance to Hive", "CALIBRATE dh  (line-of-sight %.1f)",
                            hive.lineOfSightCm);
                }
                telemetry.addData("Angle to Hive", "%+.1f deg  (yaw %.1f deg)", hive.bearingDeg, hive.yawDeg);
            }
        }

        telemetry.addData("Firing Position", describeFiring());
        telemetry.addData("Calibration", describeCalibration());
        VisionPortal.CameraState state = vision.getCameraState();
        telemetry.addData("Camera", state != null ? state.toString() : "NOT CONFIGURED");

        // --- Every group currently in view, nearest first ---
        telemetry.addLine("--- In view ---");
        if (codes.isEmpty()) {
            telemetry.addLine("(none)");
        } else {
            for (RobotVision.SeenCode code : codes) {
                telemetry.addLine(describeLine(code));
            }
        }
    }

    private static String describeAlliance(RobotVision.Alliance alliance) {
        switch (alliance) {
            case BLUE: return "BLUE";
            case RED:  return "RED";
            default:   return "UNKNOWN";
        }
    }

    private static String idRange(RobotVision.SeenCode code) {
        if (code.firstId < 0) return "?";
        return code.firstId == code.lastId
                ? String.valueOf(code.firstId)
                : code.firstId + "-" + code.lastId;
    }

    private static String describeCodeNumber(RobotVision.SeenCode code) {
        if (!code.isCluster) {
            return String.format(Locale.US, "%s (%s)", idRange(code), code.name);
        }
        return String.format(Locale.US, "%s (%s)  %d/%d tags",
                idRange(code), code.name, code.tagsSeen, code.tagsTotal);
    }

    private String describeFiring() {
        if (!vision.isCalibrated()) return "NOT CALIBRATED";
        if (!vision.isHiveSeen()) return "NO - no hive in view";
        double error = vision.getFiringErrorCm();
        if (Double.isNaN(error)) return "NO - tracking pose...";
        if (vision.isAtFiringPosition()) {
            return String.format(Locale.US, "YES (at wall, %+.1f cm)", error);
        }
        double beyond = Math.abs(error) - RobotVision.FIRING_TOLERANCE_CM;
        return String.format(Locale.US, "NO - %.1f cm too %s", beyond, error > 0 ? "far" : "close");
    }

    private String describeCalibration() {
        String dh = RobotVision.isDhCalibrated()
                ? String.format(Locale.US, "dh %.1f cm (set)", RobotVision.HIVE_ABOVE_CAMERA_CM)
                : "dh NOT SET";
        double live = vision.getLiveDhAtCalibrationCm();
        String liveText = Double.isNaN(live) ? "--" : String.format(Locale.US, "%.1f cm", live);
        return String.format(Locale.US, "%s   live dh if ground=%.0fcm: %s",
                dh, RobotVision.DH_CALIBRATION_GROUND_CM, liveText);
    }

    private static String describeLine(RobotVision.SeenCode code) {
        String marker = code.isHive ? "HIVE" : "    ";
        String alliance = code.alliance == RobotVision.Alliance.NONE ? "--  " : String.format(Locale.US, "%-4s", describeAlliance(code.alliance));
        String tags = code.tagsSeen + "/" + code.tagsTotal;
        String distance;
        if (!code.hasPose) {
            distance = "tracking...";
        } else if (code.groundDistanceCm >= 0) {
            distance = String.format(Locale.US, "%.1fcm", code.groundDistanceCm);
        } else {
            distance = String.format(Locale.US, "LoS %.1fcm", code.lineOfSightCm);
        }
        String angle = code.hasPose ? String.format(Locale.US, "%+.1fdeg", code.bearingDeg) : "";
        String id = code.isCluster ? idRange(code) : code.name;
        return String.format(Locale.US, "%s %s %-7s %s  %s  %s", marker, alliance, id, tags, distance, angle);
    }
}
