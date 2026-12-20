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

    // --- Drivetrain, in the robot's PHYSICAL frame (front = the odometry's +x) ---
    // RobotHardware's "forward" is the robot's physical BACK (see DIRECTION NOTE in the autos),
    // but the Pinpoint's +x is the physical FRONT (checked tile by tile with DetectorTest). Pedro
    // needs drive and odometry to agree, so here the drivetrain is turned 180 deg: each Pedro
    // wheel is the RobotHardware wheel diagonally opposite (front<->back, left<->right), with its
    // direction inverted. RobotHardware (TeleOp, existing autos) is unchanged.
    //   Pedro front-left  = backRightDrive  (RobotHardware FORWARD -> REVERSE)
    //   Pedro front-right = backLeftDrive   (RobotHardware REVERSE -> FORWARD)
    //   Pedro back-left   = frontRightDrive (RobotHardware FORWARD -> REVERSE)
    //   Pedro back-right  = frontLeftDrive  (RobotHardware REVERSE -> FORWARD)
    // If Tests > Odometry Test reports BOTH pods "Flipped", the physical front is the other way:
    // undo this (set DRIVE_SAME_AS_TELEOP = true) - do NOT flip the pods.
    //
    // How to decide: run DetectorTest (ODOMETER view), push the TeleOp stick FORWARD and watch the
    // Odo line. x goes UP -> TeleOp forward == Pinpoint +x -> set DRIVE_SAME_AS_TELEOP = true.
    // x goes DOWN -> keep false (the 180 deg swap above is needed).
    /** true = Pedro drives with RobotHardware's exact wheel names/directions (no 180 deg swap). */
    // true 2026-12-20: after the Y pod fix, DetectorTest showed TeleOp stick UP -> fwd UP and
    // stick LEFT -> left UP, and Max Forward Velocity failed "wrong way" with the 180 deg swap.
    public static final boolean DRIVE_SAME_AS_TELEOP = true;

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        if (DRIVE_SAME_AS_TELEOP) {
            // Same as RobotHardware.init() (TeleOp / existing autos).
            c.frontLeftName.set("frontLeftDrive");
            c.frontRightName.set("frontRightDrive");
            c.backLeftName.set("backLeftDrive");
            c.backRightName.set("backRightDrive");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        } else {
            // Turned 180 deg (see table above).
            c.frontLeftName.set("backRightDrive");
            c.frontRightName.set("backLeftDrive");
            c.backLeftName.set("frontRightDrive");
            c.backRightName.set("frontLeftDrive");
            c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        }
    });

    // --- Odometry: goBILDA Pinpoint, values shared with RobotHardware (single source of truth) ---
    // Verified 2026-12-19 by pushing the robot tile by tile (DetectorTest): pod type, both pod
    // directions and offsets are correct. No Pinpoint Tuner needed.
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
