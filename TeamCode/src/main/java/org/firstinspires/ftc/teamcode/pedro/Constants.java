package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Pedro Pathing 3 robot description: drivetrain, odometry and the Foresight path follower.
 * <p>
 * Pedro works in INCHES and RADIANS. Autos should not use these units directly: describe routes
 * with {@link Route} (cm / degrees, same as the route planner) and run them with
 * {@link RouteRunner}.
 * <p>
 * Tuning (AutoTune): start the Robot Controller, connect the laptop to the robot Wi-Fi and open
 * http://192.168.43.1:10158 . The procedures are registered in {@link Tuning}.
 */
public final class Constants {

    private Constants() {}

    // --- Drivetrain: same names and directions as RobotHardware.init() ---
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftDrive");
        c.frontRightName.set("frontRightDrive");
        c.backLeftName.set("backLeftDrive");
        c.backRightName.set("backRightDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // --- Odometry: goBILDA Pinpoint, values shared with RobotHardware (single source of truth) ---
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(RobotHardware.ODOMETRY_NAME);
        c.podType.set(RobotHardware.ODOMETRY_POD_TYPE);
        c.xPodDirection.set(RobotHardware.ODOMETRY_X_DIRECTION);
        c.yPodDirection.set(RobotHardware.ODOMETRY_Y_DIRECTION);
        c.offsetUnits.set(DistanceUnit.MM);
        c.xPodOffset.set(RobotHardware.ODOMETRY_X_POD_OFFSET_MM);
        c.yPodOffset.set(RobotHardware.ODOMETRY_Y_POD_OFFSET_MM);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
    });

    // --- Foresight (path follower). Needs values measured on THIS robot by AutoTune. ---

    /** Set to true after pasting the Foresight Tuner result below. Routes refuse to run until then. */
    public static final boolean FORESIGHT_TUNED = false;

    public static ForesightConfig foresightConfig() {
        if (!FORESIGHT_TUNED) {
            throw new IllegalStateException("Foresight is not tuned yet: run AutoTune > Foresight Tuner "
                    + "(http://192.168.43.1:10158), paste the result into pedro/Constants.java "
                    + "and set FORESIGHT_TUNED = true.");
        }
        return new ForesightConfig(c -> {
            // TODO(tuning): paste the lines from inside "c -> { ... }" of the Foresight Tuner's
            // generated code here, e.g.
            //   c.headingFeedback.set(Controller.proportional(...));
            //   c.linearBrakeCoefficients.set(Matrix.diag(..., ...));
            //   c.headingBrakeCoefficients.set(Vector2D.cartesian(..., ...));
            //   c.maxAchievableForwardVelocity.set(...);
            //   ...
        });
    }

    // --- Factories ---

    public static Mecanum drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static PinpointLocalizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Foresight foresight() {
        return new Foresight(foresightConfig());
    }

    /** Builds the follower. Re-configures and zeroes the Pinpoint, so the robot must be still. */
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), foresight());
    }

    // Keeps the imports used by the pasted tuner code from being flagged as unused.
    @SuppressWarnings("unused")
    private static final Class<?>[] PASTE_IMPORTS = {Controller.class, Matrix.class, Vector2D.class};
}
