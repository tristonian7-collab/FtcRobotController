package org.firstinspires.ftc.teamcode.telemetry.dashboard;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Route;
import org.firstinspires.ftc.teamcode.pedro.RouteRunner;
import org.firstinspires.ftc.teamcode.pedro.ScaledDrivetrain;
import org.json.JSONObject;

import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Runs routes sent from the laptop's "Route Planner" widget (team dashboard).
 * <ol>
 *   <li>Place the robot at the route's start (or anywhere, then press "Robot is here" in the
 *       widget with the start values set to where it really is).</li>
 *   <li>INIT this OpMode, then START it on the Driver Station. The widget shows READY.</li>
 *   <li>Press Play in the widget: the robot drives in a straight line to the start pose, then runs
 *       the legs. Stop in the widget (or the DS stop button) ends it; the robot then holds.</li>
 * </ol>
 * The pose is kept between plays, so the next Play drives back to the start from wherever the
 * robot ended. The live pose is streamed to the widget the whole time, also before START.
 * <p>
 * Needs Foresight tuned ({@code pedro/Constants.FORESIGHT_TUNED}); without it the widget still
 * shows the live pose but Play is refused.
 */
//@TeleOp(name = "Dashboard: Route Player", group = "Pedro")
public class RoutePlayerOpMode extends LinearOpMode {

    /** Speed cap until the widget sends its own (0.1 .. 1). */
    public static double DEFAULT_MAX_POWER = 0.5;
    static final long POSE_PERIOD_MS = 50;
    static final long STATUS_PERIOD_MS = 250;

    /** Where the robot is assumed to be at INIT. Remembered across runs (same app session). */
    private static double seedX = 152.4, seedY = 22.9, seedH = 90;

    private Localizer localizer;
    private Follower follower;
    private ScaledDrivetrain drive;
    private RouteRunner runner;
    private String state = "INIT";
    private String text = "";
    private String error = null;

    @Override
    public void runOpMode() {
        DashboardBridge.clearCommands();
        LaptopDashboard.init(null);
        if (!LaptopDashboard.ENABLED) {
            telemetry.addLine("Laptop dashboard is OFF (LaptopDashboard.ENABLED = false).");
            telemetry.update();
            waitForStart();
            return;
        }

        localizer = Constants.localizer(hardwareMap); // zeroes the Pinpoint: robot must be still
        try {
            drive = new ScaledDrivetrain(Constants.drivetrain(hardwareMap));
            drive.setScale(DEFAULT_MAX_POWER);
            follower = new Follower(localizer, drive, Constants.foresight());
            runner = new RouteRunner(this, follower)
                    .setCancelCheck(DashboardBridge::isStopRequested)
                    .setLoopListener(this::publishLive);
        } catch (IllegalStateException e) {
            error = e.getMessage(); // most likely Foresight not tuned: pose-only mode
        }
        setPose(seedX, seedY, seedH);

        while (opModeInInit()) {
            handleCommands(false);
            localizer.update();
            state = "INIT";
            text = "press START on the Driver Station";
            publishLive();
            showDriverHub();
        }

        while (opModeIsActive()) {
            handleCommands(true);
            if (!opModeIsActive()) break;
            if (follower != null) follower.update(); else localizer.update();
            state = follower != null ? "READY" : "NO_FORESIGHT";
            publishLive();
            showDriverHub();
        }

        state = "STOPPED";
        text = "OpMode stopped";
        DashboardBridge.publish(DashboardBridge.FEED_ROUTE, status());
    }

    // ------------------------------------------------------------------ commands

    private void handleCommands(boolean running) {
        DashboardBridge.Command c;
        while ((c = DashboardBridge.pollCommand()) != null) {
            try {
                switch (c.type) {
                    case DashboardBridge.CMD_SET_POSE: {
                        JSONObject o = new JSONObject(c.json);
                        setPose(o.getDouble("x"), o.getDouble("y"), o.getDouble("h"));
                        text = String.format(Locale.US, "pose set to %.1f, %.1f cm, %.0f deg", seedX, seedY, seedH);
                        break;
                    }
                    case DashboardBridge.CMD_PLAY:
                        if (!running) {
                            text = "Play ignored: press START on the Driver Station first";
                        } else if (follower == null) {
                            text = "Play ignored: " + error;
                        } else {
                            play(new JSONObject(c.json));
                        }
                        break;
                    case DashboardBridge.CMD_STOP:
                        DashboardBridge.clearStop();
                        if (follower != null && running) follower.hold(follower.pose());
                        text = "stopped";
                        break;
                    default:
                        break;
                }
            } catch (Exception e) {
                text = "error: " + e.getMessage();
            }
        }
    }

    private void play(JSONObject msg) throws Exception {
        Route route = RouteJson.parse(msg.getJSONObject("route"));
        drive.setScale(msg.optDouble("maxPower", DEFAULT_MAX_POWER));
        state = "PLAYING";
        text = "driving to start";
        DashboardBridge.publish(DashboardBridge.FEED_ROUTE, status());

        boolean ok = runner.driveTo(route.startXCm(), route.startYCm(), route.startHeadingDeg());
        if (ok) {
            text = "running legs";
            ok = runner.run(route);
        }
        text = runner.wasCancelled() ? "stopped from dashboard" : runner.status();
        if (!ok && !runner.wasCancelled() && opModeIsActive()) {
            text = "finished with problems: " + runner.status();
        }
        DashboardBridge.clearStop();
        if (opModeIsActive() && !follower.holding()) {
            follower.hold(follower.pose());
        }
        state = "READY";
        DashboardBridge.publish(DashboardBridge.FEED_ROUTE, status());
    }

    private void setPose(double x, double y, double h) {
        seedX = Math.max(0, Math.min(Route.FIELD_CM, x));
        seedY = Math.max(0, Math.min(Route.FIELD_CM, y));
        seedH = h;
        Pose p = Route.inchesPose(seedX, seedY, seedH);
        if (follower != null) {
            follower.setPose(p);
            if (follower.holding()) follower.hold(p); // don't drive back to the old hold point
        } else {
            localizer.setPose(p);
        }
    }

    // ------------------------------------------------------------------ feeds

    private void publishLive() {
        if (DashboardBridge.isDue(DashboardBridge.FEED_POSE, POSE_PERIOD_MS)) {
            Pose p = follower != null ? follower.pose() : localizer.pose();
            DashboardBridge.publish(DashboardBridge.FEED_POSE, DashboardBridge.pose(
                    p.x() * Route.CM_PER_INCH, p.y() * Route.CM_PER_INCH,
                    (Math.toDegrees(p.heading()) % 360 + 360) % 360, "pinpoint"));
        }
        if ("PLAYING".equals(state) && runner != null) {
            text = runner.status();
        }
        DashboardBridge.publishThrottled(DashboardBridge.FEED_ROUTE, status(), STATUS_PERIOD_MS);
    }

    private Map<String, Object> status() {
        Map<String, Object> m = new LinkedHashMap<>();
        m.put("state", state);
        m.put("text", text);
        m.put("leg", runner != null && "PLAYING".equals(state) ? runner.currentLeg() : 0);
        m.put("error", error);
        m.put("maxPower", drive != null ? drive.scale() : null);
        m.put("t", System.currentTimeMillis());
        return m;
    }

    private void showDriverHub() {
        Pose p = follower != null ? follower.pose() : localizer.pose();
        telemetry.addLine("Laptop: 192.168.43.1:8001 > Team Dashboard > Route Planner");
        telemetry.addData("State", state);
        telemetry.addData("Info", text);
        if (error != null) telemetry.addData("Error", error);
        telemetry.addData("Pose", "x %.1f | y %.1f cm | hdg %.0f deg",
                p.x() * Route.CM_PER_INCH, p.y() * Route.CM_PER_INCH,
                (Math.toDegrees(p.heading()) % 360 + 360) % 360);
        telemetry.update();
    }
}
