package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * goBilda RGB Indicator Light (SKU 3118-0808-0002) on a servo port, config name "statusLight".
 * <p>
 * Only knows HOW to show a color. WHEN to show which color is decided in {@link RobotVision}
 * (see its status light rules), so every TeleOp and Auto behaves the same.
 * <p>
 * Optional device: if "statusLight" is not configured, every call is a silent no-op.
 */
public class StatusLight {

    /** Named colors with their goBilda PWM servo positions. */
    public enum Color {
        OFF(0.0),
        RED(0.278),
        ORANGE(0.333),
        YELLOW(0.388),
        GREEN(0.500),
        BLUE(0.611),
        VIOLET(0.722),
        WHITE(0.999);

        public final double position;

        Color(double position) {
            this.position = position;
        }
    }

    public static final String CONFIG_NAME = "statusLight";

    private Servo servo = null;
    private Color color = null;

    /** Safe to call unguarded: a missing "statusLight" leaves this inert. */
    public void init(HardwareMap hardwareMap) {
        try {
            servo = hardwareMap.get(Servo.class, CONFIG_NAME);
        } catch (Exception e) {
            servo = null;
        }
    }

    /** Shows {@code newColor}. Only writes to the servo when the color actually changes. */
    public void set(Color newColor) {
        if (newColor == null || newColor == color) {
            return;
        }
        color = newColor;
        if (servo != null) {
            servo.setPosition(newColor.position);
        }
    }

    /** Raw PWM position, for diagnostics only (e.g. sweeping the full range). */
    public void setRawPosition(double position) {
        color = null;
        if (servo != null) {
            servo.setPosition(position);
        }
    }

    /** Last color set, or null if never set / last set via {@link #setRawPosition}. */
    public Color getColor() {
        return color;
    }

    public boolean isPresent() {
        return servo != null;
    }
}
