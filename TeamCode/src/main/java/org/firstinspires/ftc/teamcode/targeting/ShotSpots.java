package org.firstinspires.ftc.teamcode.targeting;

import org.firstinspires.ftc.teamcode.hardware.RobotVision;

/**
 * Logged shooting spots: the camera's view of the alliance hive group (los / brg / yaw, as shown
 * on the VISION view) from tiles where shots scored. Used by {@link ShotAligner} for alignment
 * (TeleOp Square and Auto) and the GREEN "in shooting position" light.
 */
public final class ShotSpots {

    /** One logged spot. */
    public static final class Spot {
        public final String tile;
        public final double losCm;
        public final double brgDeg;
        public final double yawDeg;

        Spot(String tile, double losCm, double brgDeg, double yawDeg) {
            this.tile = tile;
            this.losCm = losCm;
            this.brgDeg = brgDeg;
            this.yawDeg = yawDeg;
        }
    }

    // "In shooting position" = within ALL of these of a logged spot. TeleOp positioning drives
    // to the same tolerances, so a settled robot shows GREEN.
    public static final double LOS_TOLERANCE_CM = 3.0;   // distance
    public static final double BRG_TOLERANCE_DEG = 2.0;  // aim angle
    public static final double YAW_TOLERANCE_DEG = 4.0;  // which side of the hive (noisiest)

    /**
     * How many cm of los one degree of yaw is worth when picking the closest spot. los says how
     * far from the hive, yaw says which side of it - the two together locate the robot.
     */
    public static final double CM_PER_YAW_DEG = 1.0;

    /**
     * Spots from hive_shot_log.md (Log 3, new camera position). Each logged set is its own spot,
     * labelled tile.set. Values are relative to the tag group in view (so the tile names are just
     * labels). Positive values were written unsigned on the sheet. Made / Tried was not recorded
     * for this log. Keep in sync with hive_shot_log.md.
     */
    public static final Spot[] SPOTS = {
            new Spot("C1.1", 119.7,  +6.3,  -6.8),
            new Spot("C1.2", 118.0, -11.7, -20.6),
            new Spot("D1.2", 122.7, +10.4,  -0.3),
            new Spot("D1.3", 122.4, +22.1, +10.2),
            new Spot("E1.1",  98.6,  +5.8, +10.1),
            new Spot("E1.2",  97.0,  +6.3, +15.1),
            new Spot("E2.1",  93.2, +11.6, +26.5),
    };

    private ShotSpots() {
    }

    /** Closest logged spot by los and yaw (bearing is just a turn); null if no pose. */
    public static Spot closest(RobotVision.SeenCode seen) {
        if (seen == null || !seen.hasPose) {
            return null;
        }
        Spot best = null;
        double bestDist = Double.MAX_VALUE;
        for (Spot spot : SPOTS) {
            double dLos = seen.lineOfSightCm - spot.losCm;
            double dYaw = (seen.yawDeg - spot.yawDeg) * CM_PER_YAW_DEG;
            double dist = Math.hypot(dLos, dYaw);
            if (dist < bestDist) {
                bestDist = dist;
                best = spot;
            }
        }
        return best;
    }

    /** True if {@code seen} is within all three tolerances of {@code spot}. */
    public static boolean isAt(RobotVision.SeenCode seen, Spot spot) {
        return isWithin(seen, spot, 1.0);
    }

    /** True if {@code seen} is within all three tolerances, each multiplied by {@code scale}. */
    public static boolean isWithin(RobotVision.SeenCode seen, Spot spot, double scale) {
        return seen != null && seen.hasPose && spot != null
                && Math.abs(seen.lineOfSightCm - spot.losCm) <= LOS_TOLERANCE_CM * scale
                && Math.abs(seen.bearingDeg - spot.brgDeg) <= BRG_TOLERANCE_DEG * scale
                && Math.abs(seen.yawDeg - spot.yawDeg) <= YAW_TOLERANCE_DEG * scale;
    }

    /** The logged spot {@code seen} is currently in, or null if none. */
    public static Spot spotAt(RobotVision.SeenCode seen) {
        if (seen == null || !seen.hasPose) {
            return null;
        }
        for (Spot spot : SPOTS) {
            if (isAt(seen, spot)) {
                return spot;
            }
        }
        return null;
    }
}
