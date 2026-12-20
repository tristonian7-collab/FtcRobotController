package org.firstinspires.ftc.teamcode.hardware;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.targeting.ShotSpots;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseRaw;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Camera counterpart to {@link RobotHardware}: owns the {@link VisionPortal} and
 * {@link AprilTagProcessor} and interprets detections ("QR codes" on the Driver Hub) into plain
 * values - seen / not seen, code number, alliance, distance and angle to the hive.
 * <p>
 * Does not import Telemetry; {@code teamcode.telemetry.VisionView} renders it.
 * <p>
 * The SDK's default tag library is kept deliberately (no {@code setTagLibrary}) because that is
 * what enables the BioBuzz multi-tag cluster solve.
 * <p>
 * Every BioBuzz group (SCORING and AUDIENCE, IDs 30-45) is mounted on a hive face, so any of
 * them counts as a hive for distance / angle.
 * <p>
 * Also owns the {@link StatusLight} and the selected alliance, and sets the light on every
 * {@link #update()} so the rules are the same in every TeleOp and Auto:
 * <ul>
 *   <li>INIT (before {@link #start()}): the selected alliance color (RED or BLUE).</li>
 *   <li>RUN, in priority order:
 *     <ol>
 *       <li>GREEN - in shooting position: at least {@link #GREEN_MIN_TAGS} tags of our alliance's
 *           group are in view and the robot is within distance AND angle tolerance of a logged
 *           {@link ShotSpots} spot (with hysteresis and a short dropout hold).</li>
 *       <li>ORANGE - TeleOp is positioning (Square held, see {@link #setPositioning}).</li>
 *       <li>WHITE - a full 4-tag group of our alliance (either SCORING or AUDIENCE) is in view.</li>
 *       <li>VIOLET (purple) - only part of a group of our alliance is in view (1-3 of 4 tags).</li>
 *       <li>RED - otherwise.</li>
 *     </ol>
 *   </li>
 * </ul>
 * The alliance can only be changed during INIT; {@link #start()} locks it.
 */
public class RobotVision {

    public enum Alliance { BLUE, RED, NONE }

    // BioBuzz tag IDs, from AprilTagGameDatabase.getBioBuzzTagLibrary() in FTC SDK 12.0.
    // All four groups are on a hive.
    public static final int RED_SCORING_FIRST_ID   = 30;  // 30-33
    public static final int RED_AUDIENCE_FIRST_ID  = 34;  // 34-37
    public static final int BLUE_AUDIENCE_FIRST_ID = 38;  // 38-41
    public static final int BLUE_SCORING_FIRST_ID  = 42;  // 42-45
    public static final int TAGS_PER_CLUSTER       = 4;

    /** Matches the existing (160/145)*1.02 range calibration. Applied to line of sight. */
    public static final double DISTANCE_CALIBRATION_SCALE = (160.0 / 145.0) * 1.02;

    /**
     * Logitech C920 16:9 mode = full sensor width (4:3 modes like 640x480 crop the sides).
     * The SDK has built-in C920 calibration for 864x480. Use 1280x720 only with decimation >= 2.
     */
    public static final Size CAMERA_RESOLUTION = new Size(864, 480);

    // --- Anti motion blur ---
    /**
     * Manual exposure. Auto-exposure on the C270 picks ~30 ms+ indoors, which smears the tags as
     * soon as the robot moves. Shorter = less blur but darker image (compensate with GAIN).
     * TODO(user): tune on the field with the SDK sample ConceptAprilTagOptimizeExposure.
     */
    public static final long CAMERA_EXPOSURE_MS = 5;
    /** Manual gain, clipped to the camera's supported range. Higher = brighter but grainier. */
    public static final int CAMERA_GAIN = 250;
    /**
     * Draw the 3D axes + cube on each tag in the live view. Display only (no effect on pose),
     * but costs Control Hub CPU / frame rate. Tag outline + ID are always drawn.
     */
    public static final boolean DRAW_DEBUG_OVERLAYS = false;
    // --- Hive geometry ---
    /** Middle of the 4 tags, in the SDK's cluster frame (inches). From getBioBuzzCluster(). */
    public static final double HIVE_CENTER_X_IN = 0.0;
    public static final double HIVE_CENTER_Y_IN = 7.1874;
    public static final double HIVE_CENTER_Z_IN = -5.622;
    /**
     * TODO(user): how much higher the middle of the 4 tags is than the camera lens.
     * Calibrate from the VISION "live dh if ground=100cm" readout, or compute it as manual hive
     * tag-centre height minus measured lens height. NaN = not set.
     */
    public static final double HIVE_ABOVE_CAMERA_CM = Double.NaN;
    /** Ground distance used for the live dh calibration readout. */
    public static final double DH_CALIBRATION_GROUND_CM = 100.0;

    // --- Firing position by ground distance (legacy; the status light uses ShotSpots instead) ---
    /** TODO(user): ground distance with the robot touching the hive wall. NaN = not set. */
    public static final double FIRING_GROUND_DISTANCE_CM = Double.NaN;
    /** GREEN when |ground - FIRING_GROUND_DISTANCE_CM| <= this. */
    public static final double FIRING_TOLERANCE_CM = 10.0;

    /** One visible tag group (or stray single tag), already interpreted. Immutable. */
    public static final class SeenCode {
        public final String   name;             // "BLUE SCORING", or "Tag 583" for a single tag
        public final int      firstId;          // 42; or the single tag's exact ID
        public final int      lastId;           // 45; equals firstId for a single tag
        public final int      tagsSeen;         // 1-4 (1 for a single tag)
        public final int      tagsTotal;        // 4 for a cluster, 1 for a single tag
        public final Alliance alliance;
        public final boolean  isHive;           // any BioBuzz group (all are on a hive)
        public final boolean  isCluster;
        public final boolean  hasPose;          // false while the pose is still null
        public final double   groundDistanceCm; // -1 if !hasPose or dh unset / unknown
        public final double   lineOfSightCm;    // -1 if !hasPose
        public final double   bearingDeg;       // to the middle of the 4 tags
        public final double   yawDeg;
        public final double   pitchDeg;         // ftcPose.pitch; ~constant on a flat floor (solve sanity check)

        SeenCode(String name, int firstId, int lastId, int tagsSeen, int tagsTotal,
                 Alliance alliance, boolean isHive, boolean isCluster, boolean hasPose,
                 double groundDistanceCm, double lineOfSightCm, double bearingDeg, double yawDeg,
                 double pitchDeg) {
            this.name = name;
            this.firstId = firstId;
            this.lastId = lastId;
            this.tagsSeen = tagsSeen;
            this.tagsTotal = tagsTotal;
            this.alliance = alliance;
            this.isHive = isHive;
            this.isCluster = isCluster;
            this.hasPose = hasPose;
            this.groundDistanceCm = groundDistanceCm;
            this.lineOfSightCm = lineOfSightCm;
            this.bearingDeg = bearingDeg;
            this.yawDeg = yawDeg;
            this.pitchDeg = pitchDeg;
        }
    }

    private VisionPortal visionPortal = null;
    private AprilTagProcessor aprilTag = null;
    private boolean cameraControlsApplied = false;

    private List<SeenCode> seenCodes = Collections.emptyList();
    private SeenCode bestHive = null;
    private SeenCode primary = null;

    // --- Status light state ---
    private final StatusLight statusLight = new StatusLight();
    private Alliance alliance = Alliance.RED;
    private boolean started = false;      // false = INIT (alliance preview + selectable)
    private boolean positioning = false;  // TeleOp Square positioning is driving the robot
    private SeenCode fullAllianceGroup = null;
    private SeenCode partialAllianceGroup = null; // closest 1-3 of 4 group; only if no full group
    private ShotSpots.Spot shootingSpot = null;
    private long lastGroupSeenNanos = 0;

    /** GREEN needs at least this many of our group's 4 tags (positioning also continues on 3). */
    public static final int GREEN_MIN_TAGS = 3;
    /** Once GREEN, it stays GREEN until a tolerance is exceeded by this factor (hysteresis). */
    public static final double GREEN_EXIT_SCALE = 1.5;
    /** GREEN survives a detection dropout this long. */
    public static final double GREEN_HOLD_SECONDS = 0.25;

    /**
     * Smoothing: in RUN, a new light color must be wanted continuously for this long before the
     * light switches, so a detection that drops out for a frame or two doesn't flash the light.
     */
    public static final double LIGHT_DEBOUNCE_SECONDS = 0.25;
    private StatusLight.Color pendingColor = null;
    private long pendingSinceNanos = 0;

    /**
     * Safe to call unguarded: swallows a missing/unconfigured webcam and stays inert. Also maps
     * the status light and shows the alliance color.
     */
    public void init(HardwareMap hardwareMap, boolean enableLiveView) {
        statusLight.init(hardwareMap);
        refreshLight();
        try {
            aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(true)
                    .setDrawCubeProjection(true)
                    .setDrawTagOutline(true)
                    .setDrawTagID(true)
                    .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                    .build();

            // Force decimation to 1.0 for maximum shape sensitivity
            aprilTag.setDecimation(1.0f);

            // Resolution is set regardless of live view so pose math is identical either way.
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(CAMERA_RESOLUTION)
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .enableLiveView(enableLiveView);
            if (enableLiveView) {
                builder.setAutoStopLiveView(false);
            }
            visionPortal = builder.build();
        } catch (Exception e) {
            aprilTag = null;
            visionPortal = null;
        }
    }

    /** Refreshes the cached snapshot from the processor and the status light. Call once per loop. */
    public void update() {
        applyCameraControls();
        refreshDetections();
        refreshAllianceState();
        refreshLight();
    }

    /**
     * Sets manual exposure + gain once the camera is streaming (controls are unavailable before
     * that). Non-blocking: switches the mode on one call and sets the values on the next.
     */
    private void applyCameraControls() {
        if (cameraControlsApplied || visionPortal == null
                || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return;
        }
        try {
            ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
            if (exposure == null) {
                cameraControlsApplied = true; // camera doesn't support it; don't retry
                return;
            }
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
                return; // let the mode switch settle; set the values next loop
            }
            exposure.setExposure(CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS);
            GainControl gain = visionPortal.getCameraControl(GainControl.class);
            if (gain != null) {
                gain.setGain(Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), CAMERA_GAIN)));
            }
        } catch (Exception e) {
            // Leave the camera on auto rather than crash the OpMode.
        }
        cameraControlsApplied = true;
    }

    private void refreshDetections() {
        if (aprilTag == null) {
            seenCodes = Collections.emptyList();
            bestHive = null;
            primary = null;
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getDetections();
        List<SeenCode> codes = new ArrayList<>();
        if (detections != null) {
            for (AprilTagDetection detection : detections) {
                SeenCode code = interpret(detection);
                if (code != null) {
                    codes.add(code);
                }
            }
        }
        Collections.sort(codes, (a, b) -> Double.compare(sortKey(a), sortKey(b)));

        SeenCode hive = null;
        for (SeenCode code : codes) {
            if (code.isHive) {
                hive = code; // list is sorted nearest first
                break;
            }
        }

        seenCodes = Collections.unmodifiableList(codes);
        bestHive = hive;
        primary = hive != null ? hive : (codes.isEmpty() ? null : codes.get(0));
    }

    private static double sortKey(SeenCode code) {
        return code.hasPose ? code.lineOfSightCm : Double.MAX_VALUE;
    }

    private SeenCode interpret(AprilTagDetection detection) {
        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String name = cluster.metadata != null ? cluster.metadata.name : "CLUSTER";
            int firstId = firstIdForClusterName(name);
            Alliance alliance = allianceForClusterName(name);
            boolean isHive = firstId >= 0; // every known BioBuzz group is a hive face
            int tagsSeen = Math.max(1, Math.round(cluster.percentClusterFound * TAGS_PER_CLUSTER / 100f));

            boolean hasPose = false;
            double los = -1, ground = -1, bearing = 0, yaw = 0, pitch = 0;
            AprilTagPoseRaw raw = cluster.rawPose;
            if (raw != null && raw.R != null) {
                hasPose = true;
                // 1. Hive centre in camera frame: p = R * m + t (in detection units)
                double mx = cluster.distanceUnit.fromUnit(DistanceUnit.INCH, HIVE_CENTER_X_IN);
                double my = cluster.distanceUnit.fromUnit(DistanceUnit.INCH, HIVE_CENTER_Y_IN);
                double mz = cluster.distanceUnit.fromUnit(DistanceUnit.INCH, HIVE_CENTER_Z_IN);
                MatrixF r = raw.R;
                double px = r.get(0, 0) * mx + r.get(0, 1) * my + r.get(0, 2) * mz + raw.x;
                double py = r.get(1, 0) * mx + r.get(1, 1) * my + r.get(1, 2) * mz + raw.y;
                double pz = r.get(2, 0) * mx + r.get(2, 1) * my + r.get(2, 2) * mz + raw.z;

                // 2. Angle to hive (same formula the SDK uses for bearing)
                bearing = Math.toDegrees(Math.atan2(-px, pz));
                // 3. Line of sight, calibrated
                double norm = Math.sqrt(px * px + py * py + pz * pz);
                los = DistanceUnit.CM.fromUnit(cluster.distanceUnit, norm) * DISTANCE_CALIBRATION_SCALE;
                // 4-5. Ground distance from the height difference
                ground = groundFromLineOfSight(los);
                yaw = cluster.ftcPose != null ? cluster.ftcPose.yaw : 0;
                pitch = cluster.ftcPose != null ? cluster.ftcPose.pitch : 0;
            }
            return new SeenCode(name, firstId, firstId >= 0 ? firstId + TAGS_PER_CLUSTER - 1 : -1,
                    tagsSeen, TAGS_PER_CLUSTER, alliance, isHive, true, hasPose,
                    ground, los, bearing, yaw, pitch);
        }

        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            String name = single.metadata != null ? single.metadata.name : "Tag " + single.id;
            boolean hasPose = single.rawPose != null;
            double los = -1, bearing = 0, yaw = 0, pitch = 0;
            if (hasPose) {
                AprilTagPoseRaw raw = single.rawPose;
                double norm = Math.sqrt(raw.x * raw.x + raw.y * raw.y + raw.z * raw.z);
                los = DistanceUnit.CM.fromUnit(single.distanceUnit, norm) * DISTANCE_CALIBRATION_SCALE;
                bearing = Math.toDegrees(Math.atan2(-raw.x, raw.z));
                yaw = single.ftcPose != null ? single.ftcPose.yaw : 0;
                pitch = single.ftcPose != null ? single.ftcPose.pitch : 0;
            }
            // A stray single tag has no known height, so no ground distance.
            // Alliance comes from the ID range, so a lone red/blue tag is still attributed.
            return new SeenCode(name, single.id, single.id, 1, 1, allianceForId(single.id), false, false,
                    hasPose, -1, los, bearing, yaw, pitch);
        }
        return null;
    }

    private static double groundFromLineOfSight(double lineOfSightCm) {
        if (Double.isNaN(HIVE_ABOVE_CAMERA_CM) || lineOfSightCm < 0) {
            return -1;
        }
        double sq = lineOfSightCm * lineOfSightCm - HIVE_ABOVE_CAMERA_CM * HIVE_ABOVE_CAMERA_CM;
        return sq > 0 ? Math.sqrt(sq) : 0.0;
    }

    private static int firstIdForClusterName(String name) {
        if (name == null) return -1;
        switch (name) {
            case "RED SCORING":   return RED_SCORING_FIRST_ID;
            case "RED AUDIENCE":  return RED_AUDIENCE_FIRST_ID;
            case "BLUE AUDIENCE": return BLUE_AUDIENCE_FIRST_ID;
            case "BLUE SCORING":  return BLUE_SCORING_FIRST_ID;
            default:              return -1;
        }
    }

    /** Alliance from a BioBuzz tag ID: 30-37 = RED, 38-45 = BLUE, anything else = NONE. */
    public static Alliance allianceForId(int id) {
        if (id >= RED_SCORING_FIRST_ID && id < BLUE_AUDIENCE_FIRST_ID) return Alliance.RED;
        if (id >= BLUE_AUDIENCE_FIRST_ID && id < BLUE_SCORING_FIRST_ID + TAGS_PER_CLUSTER) {
            return Alliance.BLUE;
        }
        return Alliance.NONE;
    }

    private static Alliance allianceForClusterName(String name) {
        if (name == null) return Alliance.NONE;
        if (name.startsWith("RED")) return Alliance.RED;
        if (name.startsWith("BLUE")) return Alliance.BLUE;
        return Alliance.NONE;
    }

    // --- Snapshot accessors (never throw, valid even with no camera) ---

    /** All visible groups/tags, nearest first; empty if none. */
    public List<SeenCode> getSeenCodes() {
        return seenCodes;
    }

    /** The reference hive if one is visible, otherwise the closest group of any kind. */
    public SeenCode getPrimary() {
        return primary;
    }

    /** Closest hive group (any BioBuzz group, red or blue); null if none. */
    public SeenCode getBestHive() {
        return bestHive;
    }

    /** True if any group or tag at all is in view. */
    public boolean isCodeSeen() {
        return !seenCodes.isEmpty();
    }

    /** True if any group or single tag belonging to {@code alliance} is in view. */
    public boolean isAllianceSeen(Alliance alliance) {
        return getClosest(alliance) != null;
    }

    /** Closest visible group or tag belonging to {@code alliance}; null if none. */
    public SeenCode getClosest(Alliance alliance) {
        for (SeenCode code : seenCodes) {
            if (code.alliance == alliance) {
                return code; // list is sorted nearest first
            }
        }
        return null;
    }

    public boolean isHiveSeen() {
        return bestHive != null;
    }

    /** Ground distance to the closest hive, or -1 if none / not calibrated. */
    public double getDistanceToHiveCm() {
        return bestHive != null ? bestHive.groundDistanceCm : -1;
    }

    /** Angle to the middle of the closest hive's 4 tags; 0 if none. */
    public double getAngleToHiveDeg() {
        return bestHive != null ? bestHive.bearingDeg : 0;
    }

    public static boolean isDhCalibrated() {
        return !Double.isNaN(HIVE_ABOVE_CAMERA_CM);
    }

    public static boolean isFiringDistanceCalibrated() {
        return !Double.isNaN(FIRING_GROUND_DISTANCE_CM);
    }

    /** Both dh and the firing distance are set. */
    public boolean isCalibrated() {
        return isDhCalibrated() && isFiringDistanceCalibrated();
    }

    /**
     * Signed offset from the firing distance (positive = too far), or NaN if not calibrated or
     * no hive pose is available.
     */
    public double getFiringErrorCm() {
        if (!isCalibrated() || bestHive == null || bestHive.groundDistanceCm < 0) {
            return Double.NaN;
        }
        return bestHive.groundDistanceCm - FIRING_GROUND_DISTANCE_CM;
    }

    /** Calibrated, hive seen, and within FIRING_TOLERANCE_CM of the firing distance. */
    public boolean isAtFiringPosition() {
        double error = getFiringErrorCm();
        return !Double.isNaN(error) && Math.abs(error) <= FIRING_TOLERANCE_CM;
    }

    /**
     * Live height difference assuming the robot is exactly DH_CALIBRATION_GROUND_CM from the
     * closest hive along the floor: sqrt(lineOfSight^2 - ground^2). NaN if unavailable.
     */
    public double getLiveDhAtCalibrationCm() {
        if (bestHive == null || !bestHive.hasPose) {
            return Double.NaN;
        }
        double sq = bestHive.lineOfSightCm * bestHive.lineOfSightCm
                - DH_CALIBRATION_GROUND_CM * DH_CALIBRATION_GROUND_CM;
        return sq > 0 ? Math.sqrt(sq) : Double.NaN;
    }

    // --- Alliance / status light ---

    /** Selects the alliance. Ignored after {@link #start()} (alliance is INIT-only). */
    public void setAlliance(Alliance newAlliance) {
        if (started || newAlliance == null || newAlliance == Alliance.NONE) {
            return;
        }
        alliance = newAlliance;
        refreshAllianceState();
        refreshLight();
    }

    /** Flips RED &lt;-&gt; BLUE. Ignored after {@link #start()}. */
    public void toggleAlliance() {
        setAlliance(alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED);
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /** Call once after PLAY: locks the alliance and switches the light to the RUN rules. */
    public void start() {
        started = true;
        statusLight.set(wantedColor()); // first RUN color shows immediately
        pendingColor = null;
    }

    public boolean isStarted() {
        return started;
    }

    /** TeleOp: true while Square positioning is actively driving the robot (ORANGE). */
    public void setPositioning(boolean active) {
        positioning = active;
        refreshLight();
    }

    /** Closest group of our alliance with all 4 tags in view (SCORING or AUDIENCE); null if none. */
    public SeenCode getFullAllianceGroup() {
        return fullAllianceGroup;
    }

    /**
     * Closest cluster of our alliance with at least {@code minTags} of its 4 tags in view; null if
     * none. Used to keep positioning going when one tag blurs out for a frame.
     */
    public SeenCode getAllianceGroup(int minTags) {
        for (SeenCode code : seenCodes) { // nearest first
            if (code.alliance == alliance && code.isCluster && code.tagsSeen >= minTags) {
                return code;
            }
        }
        return null;
    }

    /** True if a full 4-tag group of our alliance is in view. */
    public boolean isFullAllianceGroupSeen() {
        return fullAllianceGroup != null;
    }

    /** True if only part (1-3 of 4 tags) of a group of our alliance is in view, and no full group. */
    public boolean isPartialAllianceGroupSeen() {
        return partialAllianceGroup != null;
    }

    /** Closest partially visible group of our alliance (1-3 of 4 tags); null if none / a full one is seen. */
    public SeenCode getPartialAllianceGroup() {
        return partialAllianceGroup;
    }

    /** The logged spot the robot is currently in (distance + angle), or null if none. */
    public ShotSpots.Spot getShootingSpot() {
        return shootingSpot;
    }

    /** True if the robot is in a logged shooting position for our alliance's full group. */
    public boolean isInShootingPosition() {
        return shootingSpot != null;
    }

    public StatusLight.Color getStatusLightColor() {
        return statusLight.getColor();
    }

    public boolean isStatusLightPresent() {
        return statusLight.isPresent();
    }

    private void refreshAllianceState() {
        SeenCode full = null;
        for (SeenCode code : seenCodes) { // nearest first
            if (code.alliance == alliance && code.isCluster && code.tagsSeen >= code.tagsTotal) {
                full = code;
                break;
            }
        }
        fullAllianceGroup = full;
        partialAllianceGroup = full == null ? getAllianceGroup(1) : null;

        // GREEN (in shooting position), made steady so it doesn't miss a correctly aimed robot:
        //  - 3 of 4 tags is enough (same as TeleOp positioning), not only a full group.
        //  - once GREEN, stay GREEN until tolerances are exceeded by GREEN_EXIT_SCALE, so noise
        //    right at the tolerance edge doesn't flip it off.
        //  - a brief detection dropout (motion blur) keeps the last spot for GREEN_HOLD_SECONDS.
        long now = System.nanoTime();
        SeenCode group = getAllianceGroup(GREEN_MIN_TAGS);
        if (group != null && group.hasPose) {
            lastGroupSeenNanos = now;
            if (shootingSpot != null && ShotSpots.isWithin(group, shootingSpot, GREEN_EXIT_SCALE)) {
                return; // still in the same spot
            }
            shootingSpot = ShotSpots.spotAt(group);
        } else if (shootingSpot != null && (now - lastGroupSeenNanos) / 1e9 >= GREEN_HOLD_SECONDS) {
            shootingSpot = null;
        }
    }

    /** The color the rules want right now, before smoothing. */
    private StatusLight.Color wantedColor() {
        if (!started) {
            return alliance == Alliance.BLUE ? StatusLight.Color.BLUE : StatusLight.Color.RED;
        } else if (shootingSpot != null) {
            return StatusLight.Color.GREEN;
        } else if (positioning) {
            return StatusLight.Color.ORANGE;
        } else if (fullAllianceGroup != null) {
            return StatusLight.Color.WHITE;
        } else if (partialAllianceGroup != null) {
            return StatusLight.Color.VIOLET;
        } else {
            return StatusLight.Color.RED;
        }
    }

    private void refreshLight() {
        StatusLight.Color wanted = wantedColor();
        StatusLight.Color shown = statusLight.getColor();
        if (!started || shown == null) {
            // INIT (alliance preview) is immediate - no detections involved.
            statusLight.set(wanted);
            pendingColor = null;
            return;
        }
        if (wanted == shown) {
            pendingColor = null; // blip ended before the debounce ran out
            statusLight.refresh(); // re-send so the light recovers after a hub reset
            return;
        }
        statusLight.refresh(); // keep showing the old color while the new one is debounced
        long now = System.nanoTime();
        if (wanted != pendingColor) {
            pendingColor = wanted;
            pendingSinceNanos = now;
        }
        if ((now - pendingSinceNanos) / 1e9 >= LIGHT_DEBOUNCE_SECONDS) {
            statusLight.set(wanted);
            pendingColor = null;
        }
    }

    public boolean isCameraAvailable() {
        return visionPortal != null && aprilTag != null;
    }

    /** Camera state, or null if no camera is configured. */
    public VisionPortal.CameraState getCameraState() {
        return visionPortal != null ? visionPortal.getCameraState() : null;
    }

    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
        aprilTag = null;
    }
}
