package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** CONTROLLER view: live snapshot of every input on one gamepad. ASCII only. */
public final class ControllerView implements TelemetryView {

    private static final float TRIGGER_DEADBAND = 0.05f;
    private static final float STICK_DEADBAND = 0.05f;

    private final Gamepad gamepad;

    public ControllerView(Gamepad gamepad) {
        this.gamepad = gamepad;
    }

    private static String b(boolean down) {
        return down ? "DOWN" : ".   ";
    }

    @Override
    public void render(Telemetry telemetry) {
        Gamepad g = gamepad;
        if (g == null) {
            telemetry.addLine("CONTROLLER: no gamepad");
            return;
        }
        telemetry.addLine(String.format(Locale.US, "Sticks     L: (%+.2f, %+.2f)   R: (%+.2f, %+.2f)",
                g.left_stick_x, g.left_stick_y, g.right_stick_x, g.right_stick_y));
        telemetry.addLine(String.format(Locale.US, "Triggers   L2: %.2f   R2: %.2f",
                g.left_trigger, g.right_trigger));
        telemetry.addLine("Bumpers    L1: " + b(g.left_bumper) + "   R1: " + b(g.right_bumper));
        telemetry.addLine("Face       Y/Tri: " + b(g.triangle) + "  B/Cir: " + b(g.circle)
                + "  A/Cro: " + b(g.cross) + "  X/Squ: " + b(g.square));
        telemetry.addLine("D-Pad      U: " + b(g.dpad_up) + "  D: " + b(g.dpad_down)
                + "  L: " + b(g.dpad_left) + "  R: " + b(g.dpad_right));
        telemetry.addLine("Sticks Btn L3: " + b(g.left_stick_button) + "  R3: " + b(g.right_stick_button));
        telemetry.addLine("System     Share: " + b(g.share) + "  Options: " + b(g.options)
                + "  PS: " + b(g.ps) + "  Touchpad: " + b(g.touchpad));

        List<String> pressed = new ArrayList<>();
        if (Math.abs(g.left_stick_x) > STICK_DEADBAND || Math.abs(g.left_stick_y) > STICK_DEADBAND) pressed.add("L-Stick");
        if (Math.abs(g.right_stick_x) > STICK_DEADBAND || Math.abs(g.right_stick_y) > STICK_DEADBAND) pressed.add("R-Stick");
        if (g.left_trigger > TRIGGER_DEADBAND) pressed.add("L2");
        if (g.right_trigger > TRIGGER_DEADBAND) pressed.add("R2");
        if (g.left_bumper) pressed.add("L1");
        if (g.right_bumper) pressed.add("R1");
        if (g.triangle) pressed.add("Triangle");
        if (g.circle) pressed.add("Circle");
        if (g.cross) pressed.add("Cross");
        if (g.square) pressed.add("Square");
        if (g.dpad_up) pressed.add("D-Up");
        if (g.dpad_down) pressed.add("D-Down");
        if (g.dpad_left) pressed.add("D-Left");
        if (g.dpad_right) pressed.add("D-Right");
        if (g.left_stick_button) pressed.add("L3");
        if (g.right_stick_button) pressed.add("R3");
        if (g.share) pressed.add("Share");
        if (g.options) pressed.add("Options");
        if (g.ps) pressed.add("PS");
        if (g.touchpad) pressed.add("Touchpad");
        telemetry.addLine("Pressed    " + (pressed.isEmpty() ? "(nothing)" : String.join(", ", pressed)));
    }
}
