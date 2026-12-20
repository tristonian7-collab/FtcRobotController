package org.firstinspires.ftc.teamcode.targeting;

import org.firstinspires.ftc.teamcode.hardware.RobotVision;

/**
 * Logged shooting spots: the camera's view of the alliance hive group (los / brg / yaw, as shown
 * on the VISION view) from tiles where shots scored. Used by {@link RobotVision} for the GREEN
 * "in shooting position" light and by {@link ShotAligner} (TeleOp Square positioning and Auto).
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
     * Spots from hive_shot_log.md (Log 2, 2026-12-12), all 2/3 or better. Values are relative to
     * the tag group in view (so the tile names are just labels). Unsigned values on the sheet
     * (yaw of D5/A6/B6/C6, brg of C6) are assumed +. Keep in sync with hive_shot_log.md.
     */
    public static final Spot[] SPOTS = {
            new Spot("B1",  90.9,  +7.2,  -7.8), // 3/4
            new Spot("C1",  94.1, +14.4,  +7.9), // 4/4
            new Spot("D1",  99.4,  +6.5, +16.7), // 4/4
            new Spot("E1", 105.3,  +3.8, +24.1), // 3/4
            new Spot("B2",  91.2, +11.0, -11.2), // 4/4
            new Spot("D2",  79.1,  +8.1, +15.2), // 3/4
            new Spot("E2",  98.1,  +9.9, +31.2), // 4/4
            new Spot("B5",  88.4, +14.1, +27.3), // 4/4
            new Spot("C5",  81.0, +13.1, +18.2), // 3/4
            new Spot("D5",  94.4, +12.3, +11.8), // 3/4
            new Spot("E5",  96.0,  +9.6, -15.0), // 2/3
            new Spot("A6", 101.8,  -0.3, +14.8), // 3/4
            new Spot("B6",  95.5, +11.6, +13.5), // 4/4
            new Spot("C6",  91.0, +14.0,  +8.0), // 4/4
            new Spot("D6",  96.4,  +3.8,  -9.8), // 4/4
            new Spot("E6", 103.6,  +0.2, -15.2), // 3/4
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
