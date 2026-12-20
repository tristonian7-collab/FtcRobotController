package org.firstinspires.ftc.teamcode.testprog;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.StatusLight;

import java.util.Locale;

/**
 * Minimal status light check (gamepad 1):
 * <ul>
 *   <li>Square: light RED.</li>
 *   <li>Circle: light BLUE.</li>
 *   <li>D-pad Up / Down: nudge the raw position +/- 0.01 from the current value, to find where
 *       a color's band actually is (copy the value into {@link StatusLight.Color}).</li>
 * </ul>
 * The light keeps the last setting. Uses {@link StatusLight} (config name "statusLight"),
 * the same class RobotVision uses, so a failure here is config / wiring, not OpMode logic.
 */
@TeleOp(name = "lightTest", group = "Test")
public class LightTest extends LinearOpMode {

    private final StatusLight light = new StatusLight();

    @Override
    public void runOpMode() {
        RobotHardware.initFlowerServo(hardwareMap); // flower servo to 0 degrees
        light.init(hardwareMap);

        telemetry.addData("statusLight mapped?",
                light.isPresent() ? "YES" : "NO - check config name \"statusLight\"");
        telemetry.addData("Controls", "Square = RED, Circle = BLUE, D-pad Up/Down = nudge");
        telemetry.update();

        waitForStart();

        double position = Double.NaN; // raw position currently sent; NaN = nothing yet
        String label = "none yet";
        boolean lastUp = false;
        boolean lastDown = false;

        while (opModeIsActive()) {
            if (gamepad1.square) {
                light.set(StatusLight.Color.RED);
                position = StatusLight.Color.RED.position;
                label = "RED";
            } else if (gamepad1.circle) {
                light.set(StatusLight.Color.BLUE);
                position = StatusLight.Color.BLUE.position;
                label = "BLUE";
            }

            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            if ((up && !lastUp) || (down && !lastDown)) {
                double start = Double.isNaN(position) ? StatusLight.Color.RED.position : position;
                position = Math.max(0.0, Math.min(1.0, start + (up ? 0.01 : -0.01)));
                light.setRawPosition(position);
                label = "raw";
            }
            lastUp = up;
            lastDown = down;

            // Re-send every loop so the light comes back by itself after a hub reset.
            if (!Double.isNaN(position)) {
                light.setRawPosition(position);
            }
            telemetry.addData("Battery", String.format(Locale.US, "%.2f V",
                    hardwareMap.voltageSensor.iterator().next().getVoltage()));

            telemetry.addData("statusLight mapped?",
                    light.isPresent() ? "YES" : "NO - check config name \"statusLight\"");
            telemetry.addData("Controls", "Square = RED, Circle = BLUE, D-pad Up/Down = nudge");
            telemetry.addData("Square pressed?", gamepad1.square ? "YES" : "no");
            telemetry.addData("Sent", Double.isNaN(position) ? label
                    : String.format(Locale.US, "%s (%.3f)", label, position));
            telemetry.update();
        }
    }
}
