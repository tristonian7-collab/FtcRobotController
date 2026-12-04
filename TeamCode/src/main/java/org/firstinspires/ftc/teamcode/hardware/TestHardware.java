package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Centralizes hardware device mapping, naming, and initialization for the robot so that
 * every OpMode (TeleOp and Autonomous) shares the exact same REV Hub configuration names,
 * motor/servo directions, and setup logic.
 * <p>
 * Usage: create one instance per OpMode and call {@link #init(HardwareMap)} at the top of
 * {@code runOpMode()}, then reference the public fields (or the helper methods below) instead
 * of mapping hardware manually.
 */
public class TestHardware {

    // --- Drivetrain (4-motor Mecanum chassis) ---

    /*
    public DcMotor frontLeftDrive  = null;
    public DcMotor frontRightDrive = null;
    public DcMotor backLeftDrive   = null;
    public DcMotor backRightDrive  = null;
    */

    // --- Pollen Shooter / Intake Group ---
    // feederMotor rolls the ball into the robot (part of the intake group).
    // feederServo is a separate ranged (positional) gate servo that pushes the ball from the
    // intake into the pollen shooter by moving to an absolute position (not power-driven).
    // The pollen shooter's hardware config name is kept as "shooterMotor" for Driver Station
    // compatibility.
    public DcMotor pollenShooter = null;
    public double pollenShooterTicksPerRev;
    public double targetPollenShooterRPM = 0.0;
    /*
    public DcMotor feederMotor = null;
    public Servo   feederServo = null;

    // --- Status Light / Sensors ---
    public Servo statusLight = null;
    public IMU imu = null;
    */
    /**
     * Initializes all hardware devices using the standard REV Hub configuration names.
     * frontLeftDrive/frontRightDrive/backLeftDrive/backRightDrive/pollenShooter
     * are required and will throw if missing from the configuration. feederMotor, feederServo,
     * statusLight, and imu are optional (left null if not found/configured) so calling code
     * should null-check them before use.
     */
    public void init(HardwareMap hardwareMap) {
        // Required devices
        /*
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backRightDrive");
        */
        pollenShooter   = hardwareMap.get(DcMotor.class, "shooterMotor");

        // Optional devices
        /*
        try {
            statusLight = hardwareMap.get(Servo.class, "statusLight");
        } catch (Exception e) {
            statusLight = null;
        }
        */

        /*
        try {
            feederServo = hardwareMap.get(Servo.class, "feederServo");
        } catch (Exception e) {
            feederServo = null;
        }
        */

        /*
        try {
            feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        } catch (Exception e) {
            feederMotor = null;
        }
        */

        /*
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
            RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logoDirection, usbDirection)));
        } catch (Exception e) {
            imu = null;
        }
        */

        // Directions (shared across all OpModes)
        /*
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        */
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        /*
        if (feederServo != null) {
            feederServo.setDirection(Servo.Direction.FORWARD);
        }
        if (feederMotor != null) {
            feederMotor.setDirection(DcMotor.Direction.FORWARD);
        }
        */
        // Zero power behavior
        /*
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        */
        // Motor modes
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooterTicksPerRev = pollenShooter.getMotorType().getTicksPerRev();
        if (pollenShooterTicksPerRev <= 0) {
            // Default fallback for 1:1 bare motor encoders (REV HD Hex 1:1 / GoBILDA 1:1 = 28 ticks/rev)
            pollenShooterTicksPerRev = 28.0;
        }
    }

    public double getPollenShooterRevs() {
        return pollenShooterTicksPerRev > 0
                ? pollenShooter.getCurrentPosition() / pollenShooterTicksPerRev : 0;
    }

    public double getPollenShooterRPM() {
        if (pollenShooter instanceof DcMotorEx && pollenShooterTicksPerRev > 0) {
            return ((DcMotorEx) pollenShooter).getVelocity() / pollenShooterTicksPerRev * 60.0;
        }
        return 0;
    }
    /**
     * Drives the 4-motor Mecanum chassis using standard forward/strafe/turn inputs,
     * normalizing power so no wheel exceeds +/-1.0.
     */
    /*
    public void driveMecanum(double forward, double strafe, double turn) {
        double flPower = forward + turn + strafe;
        double frPower = forward - turn - strafe;
        double blPower = forward + turn - strafe;
        double brPower = forward - turn + strafe;

        double max = Math.max(Math.abs(flPower), Math.max(Math.abs(frPower),
                Math.max(Math.abs(blPower), Math.abs(brPower))));
        if (max > 1.0) {
            flPower /= max;
            frPower /= max;
            blPower /= max;
            brPower /= max;
        }

        frontLeftDrive.setPower(flPower);
        frontRightDrive.setPower(frPower);
        backLeftDrive.setPower(blPower);
        backRightDrive.setPower(brPower);
    }
    */
    /** Immediately stops all drivetrain motors. */
    /*
    public void stopDrive() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }
    */
    /**
     * Sets power for the intake group (feederMotor).
     * feederServo is a separate ranged (positional) gate servo controlled via
     * {@link #setFeederServoPosition(double)}.
     */
    /*
    public void setIntakePower(double power) {
        if (feederMotor != null) {
            feederMotor.setPower(power);
        }
    }
    */

    // feederServo is a ranged (positional) servo spanning FEEDER_SERVO_FULL_RANGE_DEGREES degrees
    // of physical rotation across its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.

    /*public static final double FEEDER_SERVO_FULL_RANGE_DEGREES = 300.0;*/

    /** Converts an angle in degrees of feederServo rotation to a position delta (0.0-1.0 scale). */
    /*
    public static double feederServoDegreesToPosition(double degrees) {
        return degrees / FEEDER_SERVO_FULL_RANGE_DEGREES;
    }
    */
    /** Sets the feederServo (ranged/positional gate servo) to an absolute position, clamped to [0.0, 1.0]. */
    /*
    public void setFeederServoPosition(double position) {
        if (feederServo != null) {
            feederServo.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }
    */
    /** Returns the feederServo's last-commanded position, or 0.0 if the servo isn't present. */
    /*
    public double getFeederServoPosition() {
        return feederServo != null ? feederServo.getPosition() : 0.0;
    }
    */
    /**
     * Sets the target flywheel (pollen shooter) speed in RPM using closed-loop velocity control via DcMotorEx.
     *
     * @param targetRPM Desired motor speed in Revolutions Per Minute
     */
    public void setTargetPollenShooterRPM(double targetRPM) {
        this.targetPollenShooterRPM = targetRPM;
        if (pollenShooter instanceof DcMotorEx && pollenShooterTicksPerRev > 0) {
            double ticksPerSec = (targetRPM / 60.0) * pollenShooterTicksPerRev;
            ((DcMotorEx) pollenShooter).setVelocity(ticksPerSec);
        }
    }

    /** Returns the target flywheel (pollen shooter) speed in RPM. */
    public double getTargetPollenShooterRPM() {
        return targetPollenShooterRPM;
    }

    // --- Status Light (goBilda SKU: 3118-0808-0002 on Servo Port 1, "statusLight") ---
    // Full Range Servo config PWM pulse width positions:
    // 0.999 = Solid White
    // 0.500 = Green
    // 0.278 = Red
    /*
    public static final double STATUS_LIGHT_WHITE = 0.999;
    public static final double STATUS_LIGHT_GREEN = 0.500;
    public static final double STATUS_LIGHT_RED   = 0.278;

    public void setStatusLightColor(double position) {
        if (statusLight != null) {
            statusLight.setPosition(position);
        }
    }

    public void setStatusLightWhite() {
        setStatusLightColor(STATUS_LIGHT_WHITE);
    }

    public void setStatusLightGreen() {
        setStatusLightColor(STATUS_LIGHT_GREEN);
    }

    public void setStatusLightRed() {
        setStatusLightColor(STATUS_LIGHT_RED);
    }
    */
}
