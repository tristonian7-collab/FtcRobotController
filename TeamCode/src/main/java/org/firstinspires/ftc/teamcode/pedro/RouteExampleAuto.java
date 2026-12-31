package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Example: the route planner preset "Route part 1: C1 -> A1" (red side).
 * <p>
 * Template for new autos: paste the planner's "Pedro code" (a {@code Route.start(...)...} chain)
 * into {@link #route()}, add actions with {@code .then(...)} where the robot should stop and do
 * something, and run it.
 */
//@Autonomous(name = "Route: Part 1 C1 to A1", group = "Pedro")
public class RouteExampleAuto extends LinearOpMode {

    static Route route() {
        return Route.start(152.4, 22.9, 90)
                // leg 1: C1 -> C2
                .line(152.4, 91.4, 90)
                // leg 2: C2 -> A2
                .line(35.0, 91.4, 90)
                // (example action: the robot holds here while it runs)
                .waitSeconds(0.5)
                // leg 3: A2 -> A1, turning 90 -> 270, turn finished at 70% of the leg
                .line(35.0, 22.9, 90, 270, 0.7);
    }

    @Override
    public void runOpMode() {
        Route route = route();
        RouteRunner runner = new RouteRunner(this);
        try {
            runner.init(route);
        } catch (IllegalStateException e) {
            // Most likely Foresight not tuned yet (see pedro/Constants.java).
            telemetry.addData("Route", "CANNOT RUN: " + e.getMessage());
            telemetry.update();
            waitForStart();
            return;
        }
        telemetry.addData("Route", "ready: place robot at x %.1f, y %.1f cm, heading %.0f deg",
                route.startXCm(), route.startYCm(), route.startHeadingDeg());
        telemetry.update();

        waitForStart();
        runner.run(route);
        runner.holdFor(30); // keep holding the final pose until the period ends
    }
}
