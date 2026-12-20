package org.firstinspires.ftc.teamcode.hardware;

/**
 * Field locating: where the robot is on the field and which TILE (e.g. "B5") it is on.
 * <p>
 * Source: ODOMETRY ONLY (the goBILDA Pinpoint in {@link RobotHardware}). No cameras, no tags.
 * Position = the known start pose + how far the odometry says the robot has moved since INIT.
 * <p>
 * Field frame (cm), as seen from the audience:
 * <pre>
 *   y
 *   ^  A6 . . . . F6      (0,0)            = outer corner of A1
 *   |  .           .      (365.76, 365.76) = outer corner of F6
 *   |  .           .      +x = toward column F (columns A-F, 60.96 cm each)
 *   |  A1 . . . . F1      +y = toward the far wall (rows 1-6, 60.96 cm each)
 *   +-------------> x
 *   audience wall
 * </pre>
 * Tile centres are at 30.48, 91.44, 152.40, 213.36, 274.32, 335.28 on each axis, e.g.
 * A1 = (30.5, 30.5), C1 = (152.4, 30.5), F6 = (335.3, 335.3).
 * <p>
 * Facing (deg, CCW +): 0 = far wall (row 6), 90 = column A, 180 = audience wall (row 1),
 * -90 = column F.
 * <p>
 * Call {@link #setStart} once after {@code robot.init()} (which zeroes the odometry), then
 * {@link #update} once per loop after {@code robot.updateOdometry()}. No telemetry here.
 */
public class FieldLocator {

    // --- Field ---
    public static final double TILE_CM = 60.96;   // 24 in
    public static final int TILES_PER_SIDE = 6;
    public static final double FIELD_CM = TILE_CM * TILES_PER_SIDE; // 365.76

    /** Stay on the current tile until the robot is this far past its edge (stops flicker). */
    public static final double TILE_HYSTERESIS_CM = 8.0;
    /** Flag the position as "off field?" when it is this far outside the field edge. */
    public static final double OFF_FIELD_MARGIN_CM = 15.0;

    /** Odometry state. */
    public enum Status {
        NO_ODOMETRY,  // "odometry pod" not configured
        NOT_STARTED,  // setStart() not called
        WAITING,      // odometry calibrating / faulted: showing the start pose
        TRACKING      // start pose + odometry
    }

    // --- Start pose ---
    private boolean started = false;
    private double startXCm, startYCm, startFacingDeg;

    // --- Latest result ---
    private Status status = Status.NOT_STARTED;
    private String tile = null;
    private double xCm = Double.NaN;
    private double yCm = Double.NaN;
    private double facingDeg = Double.NaN;

    /**
     * Start pose = the CENTRE of {@code startTile}. Call once after {@code robot.init()}, with the
     * robot sitting still on that tile.
     *
     * @param startTile e.g. "C1" (= x 152.4, y 30.5)
     * @param facingDeg 0 = far wall, 90 = column A, 180 = audience wall, -90 = column F
     */
    public void setStart(String startTile, double facingDeg) {
        setStart(tileCenterXCm(startTile), tileCenterYCm(startTile), facingDeg);
    }

    /** Start pose in field cm (A1 outer corner = 0,0). */
    public void setStart(double xCm, double yCm, double facingDeg) {
        startXCm = xCm;
        startYCm = yCm;
        startFacingDeg = normalizeDeg(facingDeg);
        started = true;
        this.xCm = xCm;
        this.yCm = yCm;
        this.facingDeg = startFacingDeg;
        tile = tileAt(xCm, yCm);
        status = Status.WAITING;
    }

    /** Recomputes the position from the odometry. Call once per loop. */
    public void update(RobotHardware robot) {
        if (robot == null || !robot.isOdometryPresent()) {
            status = Status.NO_ODOMETRY;
            return;
        }
        if (!started) {
            status = Status.NOT_STARTED;
            return;
        }
        if (!robot.isOdometryReady()) {
            status = Status.WAITING; // keep the last position
            return;
        }

        // Odometry is relative to the robot at INIT: fwd = start facing, left = 90 deg CCW of it.
        // Turn it into the field frame (start heading measured CCW from +x = facing + 90).
        double fwd = robot.getOdometryXCm();
        double left = robot.getOdometryYCm();
        double h = Math.toRadians(startFacingDeg + 90.0);
        xCm = startXCm + fwd * Math.cos(h) - left * Math.sin(h);
        yCm = startYCm + fwd * Math.sin(h) + left * Math.cos(h);
        facingDeg = normalizeDeg(startFacingDeg + robot.getOdometryHeadingDeg());
        status = Status.TRACKING;

        if (tile == null || !isInsideTile(tile, xCm, yCm, TILE_HYSTERESIS_CM)) {
            tile = tileAt(xCm, yCm);
        }
    }

    // --- Tile math ---

    /** Tile name ("A1".."F6") for a field position; clamped to the field edge. */
    public static String tileAt(double xCm, double yCm) {
        int col = clampIndex((int) Math.floor(xCm / TILE_CM));
        int row = clampIndex((int) Math.floor(yCm / TILE_CM));
        return "" + (char) ('A' + col) + (row + 1);
    }

    /** Centre x of a tile's column, e.g. "C1" -> 152.4. */
    public static double tileCenterXCm(String tile) {
        return (tile.charAt(0) - 'A' + 0.5) * TILE_CM;
    }

    /** Centre y of a tile's row, e.g. "C1" -> 30.48. */
    public static double tileCenterYCm(String tile) {
        return (tile.charAt(1) - '1' + 0.5) * TILE_CM;
    }

    /** True if (x, y) is inside {@code tile} grown by {@code marginCm} on every side. */
    public static boolean isInsideTile(String tile, double xCm, double yCm, double marginCm) {
        int col = tile.charAt(0) - 'A';
        int row = tile.charAt(1) - '1';
        double minX = col * TILE_CM - marginCm;
        double minY = row * TILE_CM - marginCm;
        // Edge tiles extend outward forever, matching the clamp in tileAt.
        boolean inX = (col == 0 || xCm >= minX)
                && (col == TILES_PER_SIDE - 1 || xCm <= minX + TILE_CM + 2 * marginCm);
        boolean inY = (row == 0 || yCm >= minY)
                && (row == TILES_PER_SIDE - 1 || yCm <= minY + TILE_CM + 2 * marginCm);
        return inX && inY;
    }

    /** True for C3, C4, D3, D4 - under the hive, the robot can't really be there. */
    public static boolean isUnderHive(String tile) {
        if (tile == null) return false;
        char col = tile.charAt(0);
        char row = tile.charAt(1);
        return (col == 'C' || col == 'D') && (row == '3' || row == '4');
    }

    private static int clampIndex(int i) {
        return Math.max(0, Math.min(TILES_PER_SIDE - 1, i));
    }

    private static double normalizeDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) d -= 360.0;
        if (d <= -180.0) d += 360.0;
        return d;
    }

    // --- Accessors ---

    public Status getStatus() { return status; }

    /** Current tile ("A1"); null until {@link #setStart}. */
    public String getTile() { return tile; }

    /** cm from the A1 outer corner toward column F; NaN until {@link #setStart}. */
    public double getXCm() { return xCm; }

    /** cm from the A1 outer corner toward the far wall; NaN until {@link #setStart}. */
    public double getYCm() { return yCm; }

    /** 0 = far wall, 90 = column A, 180 = audience wall, -90 = column F. */
    public double getFacingDeg() { return facingDeg; }

    /** True if the position is more than OFF_FIELD_MARGIN_CM outside the field (drift / bad setup). */
    public boolean isOffField() {
        return xCm < -OFF_FIELD_MARGIN_CM || yCm < -OFF_FIELD_MARGIN_CM
                || xCm > FIELD_CM + OFF_FIELD_MARGIN_CM || yCm > FIELD_CM + OFF_FIELD_MARGIN_CM;
    }
}
