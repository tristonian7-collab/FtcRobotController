package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * goBilda RGB Indicator Light (SKU 3118-0808-0002) on a servo port, config name "statusLight".
 * <p>
 * Only knows HOW to show a color. WHEN to show which color is decided in {@link RobotVision}
 * (see its status light rules), so every TeleOp and Auto behaves the same.
 * <p>
 * Optional device: if "statusLight" is not configured, every call is a silent no-op.
 */
public class StatusLight {

    /**
     * Named colors with their goBilda PWM servo positions, for a 600-2400 us pulse range (forced
     * in {@link #init}). Red's band starts right at ~1100 us, where 0.278 sits on the OFF/RED edge,
     * so it is nudged into the band.
     */
    public enum Color {
        OFF(0.0),
        RED(0.300),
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

    /** Pulse range the Color positions assume (SDK default servo range). */
    public static final double PWM_MIN_US = 600;
    public static final double PWM_MAX_US = 2400;

    private Servo servo = null;
    private Color color = null;

    /** Safe to call unguarded: a missing "statusLight" leaves this inert. */
    public void init(HardwareMap hardwareMap) {
        try {
            servo = hardwareMap.get(Servo.class, CONFIG_NAME);
            // Force the range so colors don't shift with the device type chosen in the config
            // (e.g. "goBILDA Servo" uses 500-2500 us, which turns RED into OFF).
            if (servo instanceof ServoImplEx) {
                ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            }
        } catch (Exception e) {
            servo = null;
        }
    }

    /**
     * Shows {@code newColor}. Always forwards to the servo, even if the color is unchanged: if the
     * hub resets (voltage dip, ESD) it disables the PWM output, and re-sending is what turns the
     * light back on. The SDK already skips identical writes, so this is cheap.
     */
    public void set(Color newColor) {
        if (newColor == null) {
            return;
        }
        color = newColor;
        if (servo != null) {
            servo.setPosition(newColor.position);
        }
    }

    /** Re-sends the current color (call every loop) so the light recovers after a hub reset. */
    public void refresh() {
        set(color);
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
