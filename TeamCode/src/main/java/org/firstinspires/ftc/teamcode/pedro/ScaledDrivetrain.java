package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;

import java.util.Map;

/**
 * Wraps a Pedro drivetrain and multiplies every drive command by {@link #setScale scale}
 * (0..1). A blunt speed cap for testing routes (e.g. from the laptop Route Player): the follower
 * still corrects toward the path, the robot just gets there slower. Use 1.0 for real autos.
 */
public final class ScaledDrivetrain implements Drivetrain {

    private final Drivetrain inner;
    private volatile double scale = 1.0;

    public ScaledDrivetrain(Drivetrain inner) {
        this.inner = inner;
    }

    /** 0.1 .. 1.0 */
    public void setScale(double scale) {
        this.scale = Math.max(0.1, Math.min(1.0, scale));
    }

    public double scale() {
        return scale;
    }

    @Override
    public void drive(DrivePowers powers, boolean voltageCompensate) {
        double s = scale;
        inner.drive(s >= 1.0 ? powers
                : new DrivePowers(powers.forward() * s, powers.strafe() * s, powers.turn() * s),
                voltageCompensate);
    }

    @Override
    public double maxScaling(DrivePowers a, DrivePowers b) {
        return inner.maxScaling(a, b);
    }

    @Override
    public void stop() {
        inner.stop();
    }

    @Override
    public void stop(boolean brake) {
        inner.stop(brake);
    }

    @Override
    public Map<String, Object> debug() {
        return inner.debug();
    }

    @Override
    public double interpolateAcceleration(double a, double b, double c) {
        return inner.interpolateAcceleration(a, b, c);
    }

    @Override
    public double interpolateVelocity(double a, double b, double c) {
        return inner.interpolateVelocity(a, b, c);
    }
}
