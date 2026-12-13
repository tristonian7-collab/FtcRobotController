package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.StatusLight;

/**
 * Standalone diagnostic OpMode for the status light ONLY.
 * <p>
 * Goes through {@link StatusLight} (the same class RobotVision uses) so that if the light doesn't
 * light up here, the problem is in the hardware configuration / mapping (wrong name, wrong port,
 * bad wiring) and not in any OpMode's logic.
 * <p>
 * From INIT onward, cycles through every named {@link StatusLight.Color}.
 */
//@TeleOp(name = "Status Light Test", group = "Test")
public class StatusLightTest extends LinearOpMode {

    // How long to hold each color before advancing to the next one
    private static final double SECONDS_PER_COLOR = 1.0;

    private final StatusLight light = new StatusLight();

    @Override
    public void runOpMode() {
        light.init(hardwareMap);

        StatusLight.Color[] colors = StatusLight.Color.values();
        ElapsedTime colorTimer = new ElapsedTime();
        int colorIndex = 0;

        // Cycle continuously during INIT and RUN.
        while (!isStopRequested()) {
            if (colorTimer.seconds() >= SECONDS_PER_COLOR) {
                colorIndex = (colorIndex + 1) % colors.length;
                colorTimer.reset();
            }
            StatusLight.Color color = colors[colorIndex];
            light.set(color);

            telemetry.addData("Status", isStarted() ? "RUNNING - cycling colors" : "INIT - cycling colors");
            telemetry.addData("statusLight hardware mapped?",
                    light.isPresent() ? "YES" : "NO - check REV Hub config name \"statusLight\"");
            telemetry.addData("Color", "%s (%.3f)", color, color.position);
            telemetry.update();
        }
    }
}
