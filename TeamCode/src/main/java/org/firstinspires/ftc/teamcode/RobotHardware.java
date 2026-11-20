package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Centralizes hardware device mapping, naming, and initialization for the robot so that
 * every OpMode (TeleOp and Autonomous) shares the exact same REV Hub configuration names,
 * motor/servo directions, and setup logic.
 * <p>
 * Usage: create one instance per OpMode and call {@link #init(HardwareMap)} at the top of
 * {@code runOpMode()}, then reference the public fields (or the helper methods below) instead
 * of mapping hardware manually.
 */
public class RobotHardware {

    // --- Drivetrain (4-motor Mecanum chassis) ---
    public DcMotor frontLeftDrive  = null;
    public DcMotor frontRightDrive = null;
    public DcMotor backLeftDrive   = null;
    public DcMotor backRightDrive  = null;

    // --- Shooter / Intake Group ---
    // feederMotor rolls the ball into the robot (part of the intake group).
    // nectarFeederServo is a separate ranged (positional) gate servo that pushes the ball from the
    // intake into the shooter by moving to an absolute position (not power-driven).
    public DcMotor shooter     = null;
    public double ticksPerRev;
    public double targetShooterRPM   = 0.0;

    // Default target flywheel (shooter) speed in RPM, shared by every OpMode (TeleOp and
    // Autonomous) so shooting speed stays consistent across modes. The getter/setter below
    // still allow an individual OpMode to override this with a different target RPM later if
    // ever needed; none currently do.

    // TODO: this is 0 for now but set back to 25 after done testing
    public static final double DEFAULT_SHOOTER_RPM = 0.0;
    // TODO:                                         ^^^^

    public DcMotor feederMotor = null;
    public Servo   nectarFeederServo = null;
    public Servo   pollenFeederServo = null;
    public Servo   rampServo = null;


    // --- Status Light / Sensors ---
    public Servo statusLight = null;
    public IMU imu = null;

    /**
     * Initializes all hardware devices using the standard REV Hub configuration names.
     * frontLeftDrive/frontRightDrive/backLeftDrive/backRightDrive/shooter
     * are required and will throw if missing from the configuration. feederMotor, nectarFeederServo,
     * statusLight, and imu are optional (left null if not found/configured) so calling code
     * should null-check them before use.
     */
    public void init(HardwareMap hardwareMap) {
        // Required devices
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backRightDrive");
        shooter         = hardwareMap.get(DcMotor.class, "shooterMotor");

        // Optional devices
        try {
            statusLight = hardwareMap.get(Servo.class, "statusLight");
        } catch (Exception e) {
            statusLight = null;
        }

        try {
            nectarFeederServo = hardwareMap.get(Servo.class, "feederServo");
        } catch (Exception e) {
            nectarFeederServo = null;
        }

        try {
            pollenFeederServo = hardwareMap.get(Servo.class, "pollenFeederServo");
        } catch (Exception e) {
            pollenFeederServo = null;
        }

        try {
            rampServo = hardwareMap.get(Servo.class, "rampServo");
        } catch (Exception e) {
            rampServo = null;
        }

        try {
            feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        } catch (Exception e) {
            feederMotor = null;
        }

        try {
            imu = hardwareMap.get(IMU.class, "imu");
            RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
            RevHubOrientationOnRobot.UsbFacingDirection usbDirection = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logoDirection, usbDirection)));
        } catch (Exception e) {
            imu = null;
        }

        // Directions (shared across all OpModes)
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        if (nectarFeederServo != null) {
            nectarFeederServo.setDirection(Servo.Direction.FORWARD);
        }
        if (pollenFeederServo != null) {
            pollenFeederServo.setDirection(Servo.Direction.FORWARD);
        }
        if (rampServo != null) {
            rampServo.setDirection(Servo.Direction.FORWARD);
        }
        if (feederMotor != null) {
            feederMotor.setDirection(DcMotor.Direction.FORWARD);
        }

        // Zero power behavior
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Motor modes
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ticksPerRev = shooter.getMotorType().getTicksPerRev();
        if (ticksPerRev <= 0) {
            // Default fallback for 1:1 bare motor encoders (REV HD Hex 1:1 / GoBILDA 1:1 = 28 ticks/rev)
            ticksPerRev = 28.0;
        }
    }

    public double getMotorRevs() {
        return ticksPerRev > 0 ? shooter.getCurrentPosition() / ticksPerRev : 0;
    }

    public double getMotorRPM() {
        if (shooter instanceof DcMotorEx && ticksPerRev > 0) {
            return ((DcMotorEx) shooter).getVelocity() / ticksPerRev * 60.0;
        }
        return 0;
    }
    /**
     * Drives the 4-motor Mecanum chassis using standard forward/strafe/turn inputs,
     * normalizing power so no wheel exceeds +/-1.0.
     */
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

    /** Immediately stops all drivetrain motors. */
    public void stopDrive() {
        frontLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backLeftDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    /**
     * Sets power for the intake group (feederMotor).
     * nectarFeederServo is a separate ranged (positional) gate servo controlled via
     * {@link #setFeederServoPosition(double)}.
     */
    public void setIntakePower(double power) {
        if (feederMotor != null) {
            feederMotor.setPower(power);
        }
    }

    // nectarFeederServo is a ranged (positional) servo spanning FEEDER_SERVO_FULL_RANGE_DEGREES degrees
    // of physical rotation across its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static final double NECTAR_FEEDER_SERVO_FULL_RANGE_DEGREES = 300.0;

    /** Converts an angle in degrees of nectarFeederServo rotation to a position delta (0.0-1.0 scale). */
    public static double nectarFeederServoDegreesToPosition(double degrees) {
        return degrees / NECTAR_FEEDER_SERVO_FULL_RANGE_DEGREES;
    }

    /** Sets the nectarFeederServo (ranged/positional gate servo) to an absolute position, clamped to [0.0, 1.0]. */
    public void setFeederServoPosition(double position) {
        if (nectarFeederServo != null) {
            nectarFeederServo.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    /** Returns the nectarFeederServo's last-commanded position, or 0.0 if the servo isn't present. */
    public double getFeederServoPosition() {
        return nectarFeederServo != null ? nectarFeederServo.getPosition() : 0.0;
    }

    // pollenFeederServo is a separate ranged (positional) gate servo, same style as nectarFeederServo
    // above, spanning POLLEN_FEEDER_SERVO_FULL_RANGE_DEGREES degrees of physical rotation across
    // its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static final double POLLEN_FEEDER_SERVO_FULL_RANGE_DEGREES = 300.0;

    /** Sets the pollenFeederServo (ranged/positional gate servo) to an absolute position, clamped to [0.0, 1.0]. */
    public void setPollenFeederServoPosition(double position) {
        if (pollenFeederServo != null) {
            pollenFeederServo.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    /** Returns the pollenFeederServo's last-commanded position, or 0.0 if the servo isn't present. */
    public double getPollenFeederServoPosition() {
        return pollenFeederServo != null ? pollenFeederServo.getPosition() : 0.0;
    }

    // rampFeederServo is a ranged (positional) servo spanning FEEDER_SERVO_FULL_RANGE_DEGREES degrees
    // of physical rotation across its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static final double RAMP_SERVO_FULL_RANGE_DEGREES = 300.0;

    /** Converts an angle in degrees of rampServo rotation to a position delta (0.0-1.0 scale). */
    public static double rampServoDegreesToPosition(double degrees) {
        return degrees / RAMP_SERVO_FULL_RANGE_DEGREES;
    }

    /** Sets the rampServo (ranged/positional gate servo) to an absolute position, clamped to [0.0, 1.0]. */
    public void setRampServoPosition(double position) {
        if (rampServo != null) {
            rampServo.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    /** Returns the rampFeederServo's last-commanded position, or 0.0 if the servo isn't present. */
    public double getRampServoPosition() {
        return rampServo != null ? rampServo.getPosition() : 0.0;
    }


    /**
     * Sets the target flywheel (shooter) speed in RPM using closed-loop velocity control via DcMotorEx.
     *
     * @param targetRPM Desired motor speed in Revolutions Per Minute
     */
    public void setTargetShooterRPM(double targetRPM) {
        this.targetShooterRPM = targetRPM;
        if (shooter instanceof DcMotorEx && ticksPerRev > 0) {
            double ticksPerSec = (targetRPM / 60.0) * ticksPerRev;
            ((DcMotorEx) shooter).setVelocity(ticksPerSec);
        }
    }

    /** Returns the target flywheel (shooter) speed in RPM. */
    public double getTargetShooterRPM() {
        return targetShooterRPM;
    }

    // --- Status Light (goBilda SKU: 3118-0808-0002 on Servo Port 1, "statusLight") ---
    // Full Range Servo config PWM pulse width positions:
    // 0.999 = Solid White
    // 0.500 = Green
    // 0.278 = Red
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
}
