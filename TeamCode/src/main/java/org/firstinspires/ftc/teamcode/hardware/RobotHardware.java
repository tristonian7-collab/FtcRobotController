package org.firstinspires.ftc.teamcode.hardware;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Centralizes hardware device mapping, naming, and initialization for the robot so that
 * every OpMode (TeleOp and Autonomous) shares the exact same REV Hub configuration names,
 * motor/servo directions, and setup logic.
 * <p>
 * Usage: create one instance per OpMode and call {@link #init(HardwareMap)} at the top of
 * {@code runOpMode()}, then reference the public fields (or the helper methods below) instead
 * of mapping hardware manually.
 * <p>
 * This class only actuates hardware and exposes getters. It deliberately has no telemetry or
 * logging code: the STATE view in {@code teamcode.telemetry.StateView} reads the getters
 * below, and OpModes write their own command-log lines.
 * <p>
 * Live tuning (Panels, http://192.168.43.1:8001, Configurables widget): every {@code static}
 * field that is NOT {@code final} is listed under "RobotHardware" and can be edited while an
 * OpMode runs. {@code final} fields (hardware names, odometry setup) are hidden on purpose.
 * Edits are lost when the app restarts: copy final values back into this file.
 * When an edit takes effect:
 * <ul>
 *   <li>Servo positions, drive calibration: the next time they are used (immediately).</li>
 *   <li>Shooter PIDF: when the OpMode calls {@link #applyShooterPidfIfChanged()} (the driver
 *       TeleOp does, every loop), otherwise at the next {@link #init}.</li>
 *   <li>DEFAULT_POLLEN_SHOOTER_RPM / DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM: next OpMode (they
 *       seed per-OpMode settings). DEFAULT_NECTAR_SHOOTER_RPM: immediately in TeleOp.</li>
 * </ul>
 */
@Configurable
public class RobotHardware {

    // --- Default Shooter Speed Constants (RPM) ---
    /**
     * Pollen speed: the single setting shared by every OpMode (TeleOp and all Autos).
     * Change it here, nowhere else (or live from Panels; edits last until the app restarts).
     */
    public static double DEFAULT_POLLEN_SHOOTER_RPM = 25.5; // (2026-12-19)
    /** Nectar speed (only the TeleOps run the nectar shooter). */
    public static double DEFAULT_NECTAR_SHOOTER_RPM = 27.0; // (2026-12-19)

    // --- Shooter velocity PIDF (single source of truth, applied by init() for every OpMode) ---
    // Plain doubles (not PIDFCoefficients objects) so Panels lists them in Configurables.
    // RUN_USING_ENCODER velocity gains. init() writes them to the motors for every OpMode.
    /**
     * true = the first init() after the app starts copies each motor's current (firmware default)
     * gains into the fields below, so nothing changes until you edit them (refresh the Panels page
     * to see the copied values). Once tuned: paste the values below and set this to false.
     */
    public static final boolean SEED_SHOOTER_PIDF_FROM_MOTOR = true;
    public static double NECTAR_P = 0.0;
    public static double NECTAR_I = 0.0;
    public static double NECTAR_D = 0.0;
    public static double NECTAR_F = 0.0;
    public static double POLLEN_P = 0.0;
    public static double POLLEN_I = 0.0;
    public static double POLLEN_D = 0.0;
    public static double POLLEN_F = 0.0;
    private static boolean shooterPidfSeeded = false;

    // --- Time-based drive calibration (single source of truth, shared by every Autonomous) ---
    public static double DRIVE_SPEED = 0.5;
    public static double CM_PER_SECOND = 71.33; // 214cm / 3.0s

    // Calibration for straight line
    public static double LEFT_P_SCALE = 0.959;
    public static double RIGHT_P_SCALE = 1.00;

    // Ramping constants to fix jerk and drift
    public static long RAMP_UP_TIME_MS = 500;
    public static long RAMP_DOWN_TIME_MS = 500;

    // Compensation offsets
    public static double START_COMPENSATION = 0.0;
    public static double STOP_COMPENSATION = 0.08;

    // Turn calibration: TURN_SPEED for TURN_SECONDS = 90 degrees
    public static double TURN_SPEED = 0.33;
    public static double TURN_SECONDS = 1.0;

    // OpMode used by the blocking drive helpers for opModeIsActive()/idle(), plus an optional
    // hook run on every iteration of those blocking loops (e.g. to refresh telemetry and poll
    // the view toggle). Both are optional; see attach() and setLoopHook().
    private LinearOpMode opMode = null;
    private Runnable loopHook = null;

    // --- Drivetrain (4-motor Mecanum chassis) ---
    public DcMotor frontLeftDrive  = null;
    public DcMotor frontRightDrive = null;
    public DcMotor backLeftDrive   = null;
    public DcMotor backRightDrive  = null;

    // --- Pollen Shooter / Intake Group ---
    // feederMotor rolls the ball into the robot (part of the intake group).
    // nectarFeederServo is a separate ranged (positional) gate servo that pushes the ball from the
    // intake into the pollen shooter by moving to an absolute position (not power-driven).
    // The pollen shooter's hardware config name is kept as "shooterMotor" for Driver Station
    // compatibility.
    public DcMotor pollenShooter = null;
    public double pollenShooterTicksPerRev;
    public double targetPollenShooterRPM = 0.0;

    // Pollen shooter speed setting used by TeleOp (starts at DEFAULT_POLLEN_SHOOTER_RPM).
    private double pollenShooterRPMSetting = DEFAULT_POLLEN_SHOOTER_RPM;

    // --- Nectar Shooter (2nd flywheel) ---
    // Closed loop: encoder driven via DcMotorEx velocity control in RPM (RUN_USING_ENCODER).
    public DcMotor nectarShooter = null;
    public double nectarShooterTicksPerRev;
    public double targetNectarShooterRPM = 0.0;

    // Nectar shooter speed while the flower is open (starts at
    // DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM; TeleOp D-pad Up/Down adjusts it during INIT).
    private double flowerOpenNectarShooterRPMSetting = DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM;

    // Gains last written to each shooter (copies), so applyShooterPidfIfChanged() only writes
    // to the hub when a value actually changed.
    private PIDFCoefficients appliedPollenPidf = null;
    private PIDFCoefficients appliedNectarPidf = null;

    public DcMotor feederMotor = null;
    public Servo   nectarFeederServo = null;
    public Servo   pollenFeederServo = null;
    public Servo   rampServo = null;

    // --- Flower servo ---
    /** REV Hub config name of the flower servo. */
    public static final String FLOWER_SERVO_NAME = "flowerServo";
    /** Start position = 0 degrees (servo position 0.0, one end of its travel). */
    public static final double FLOWER_SERVO_START_POSITION = 0.0;
    /** The flower servo's full travel in degrees (position 0.0 -> 1.0): a 300 deg servo. */
    public static double FLOWER_SERVO_FULL_RANGE_DEGREES = 300.0;
    /** Angle the flower servo moves to when TeleOp X (cross) toggles it open. */
    public static double FLOWER_SERVO_OPEN_DEGREES = 110.0;
    /**
     * While the flower is open, TeleOp runs the NECTAR shooter at this speed (RPM) instead of
     * {@link #DEFAULT_NECTAR_SHOOTER_RPM}. The pollen shooter speed does not change.
     */
    public static double DEFAULT_FLOWER_OPEN_NECTAR_SHOOTER_RPM = 11.0;
    public Servo   flowerServo = null;


    // --- Sensors ---
    // The status light is NOT here: see StatusLight (owned and driven by RobotVision).
    public IMU imu = null;

    // --- Odometry (goBILDA Pinpoint, I2C bus 1 port 3) ---
    /** Config name of the Pinpoint Odometry Computer (type "goBILDA Pinpoint Odometry Computer"). */
    public static final String ODOMETRY_NAME = "odometry pod";
    /**
     * TODO(user): pod offsets from the robot's centre, in mm. X pod (the one that rolls when the
     * robot drives forward): how far LEFT of centre (+left, -right). Y pod (rolls when strafing):
     * how far FORWARD of centre (+forward, -back). "Forward" = the robot's PHYSICAL front.
     */
    public static final double ODOMETRY_X_POD_OFFSET_MM = 0.0;   // on the robot's centre line (also used by pedro.Constants)
    public static final double ODOMETRY_Y_POD_OFFSET_MM = -35.0; // 3.5 cm behind centre
    /** TODO(user): SWINGARM or 4_BAR, whichever goBILDA pods are on the robot. */
    public static final GoBildaPinpointDriver.GoBildaOdometryPods ODOMETRY_POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    /**
     * TODO(user): X must count UP when the robot drives physically forward, Y must count UP when
     * it strafes physically LEFT. Check on the VISION view's Odo line and flip as needed.
     */
    public static final GoBildaPinpointDriver.EncoderDirection ODOMETRY_X_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    // FORWARD (re-checked 2026-12-20): with Pedro using TeleOp's wheel mapping
    // (pedro.Constants.DRIVE_SAME_AS_TELEOP = true), TeleOp stick LEFT must make the Odo "left"
    // go UP. REVERSED made Foresight Tuner > Max Strafe Velocity fail "wrong way on STRAFE LEFT".
    public static final GoBildaPinpointDriver.EncoderDirection ODOMETRY_Y_DIRECTION =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public GoBildaPinpointDriver odometry = null;

    /**
     * Initializes all hardware devices using the standard REV Hub configuration names.
     * frontLeftDrive/frontRightDrive/backLeftDrive/backRightDrive/pollenShooter/nectarShooter
     * are required and will throw if missing from the configuration. feederMotor, nectarFeederServo,
     * and imu are optional (left null if not found/configured) so calling code
     * should null-check them before use.
     */
    public void init(HardwareMap hardwareMap) {
        // Required devices
        frontLeftDrive  = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive   = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive  = hardwareMap.get(DcMotor.class, "backRightDrive");
        pollenShooter   = hardwareMap.get(DcMotor.class, "shooterMotor");
        nectarShooter   = hardwareMap.get(DcMotor.class, "nectarShooter");

        // Optional devices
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

        // Flower servo: optional; moved to 0 degrees at the start of every OpMode.
        flowerServo = initFlowerServo(hardwareMap);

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

        // Odometry: optional. Zeroed here, so the robot must be still during INIT (~0.25 s).
        try {
            odometry = hardwareMap.get(GoBildaPinpointDriver.class, ODOMETRY_NAME);
            odometry.setOffsets(ODOMETRY_X_POD_OFFSET_MM, ODOMETRY_Y_POD_OFFSET_MM, DistanceUnit.MM);
            odometry.setEncoderResolution(ODOMETRY_POD_TYPE);
            odometry.setEncoderDirections(ODOMETRY_X_DIRECTION, ODOMETRY_Y_DIRECTION);
            odometry.resetPosAndIMU();
        } catch (Exception e) {
            odometry = null;
        }

        // Directions (shared across all OpModes)
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        pollenShooter.setDirection(DcMotor.Direction.FORWARD);
        nectarShooter.setDirection(DcMotor.Direction.REVERSE);
        if (nectarFeederServo != null) {
            nectarFeederServo.setDirection(Servo.Direction.FORWARD);
        }
        if (pollenFeederServo != null) {
            pollenFeederServo.setDirection(Servo.Direction.FORWARD);
        }
        if (rampServo != null) {
            rampServo.setDirection(Servo.Direction.REVERSE);
        }
        if (feederMotor != null) {
            feederMotor.setDirection(DcMotor.Direction.FORWARD);
        }

        // Zero power behavior
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Motor modes (Both Pollen and Nectar shooters are encoder driven closed-loop PID)
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooterTicksPerRev = pollenShooter.getMotorType().getTicksPerRev();
        if (pollenShooterTicksPerRev <= 0) {
            // Default fallback for 1:1 bare motor encoders (REV HD Hex 1:1 / GoBILDA 1:1 = 28 ticks/rev)
            pollenShooterTicksPerRev = 28.0;
        }

        nectarShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Since nectar shooter is the exact same motor model with the exact same gearing as pollen shooter,
        // share pollenShooterTicksPerRev to prevent any Control Hub configuration type mismatches.
        nectarShooterTicksPerRev = pollenShooterTicksPerRev;

        // Shooter velocity PIDF: same gains for every OpMode (see NECTAR_P.. / POLLEN_P..).
        // First run after app start (if SEED_SHOOTER_PIDF_FROM_MOTOR): copy the motor's current
        // gains in, so they are visible/editable in Panels.
        if (SEED_SHOOTER_PIDF_FROM_MOTOR && !shooterPidfSeeded) {
            PIDFCoefficients pollen = readShooterPidf(pollenShooter);
            if (pollen != null) {
                POLLEN_P = pollen.p;
                POLLEN_I = pollen.i;
                POLLEN_D = pollen.d;
                POLLEN_F = pollen.f;
            }
            PIDFCoefficients nectar = readShooterPidf(nectarShooter);
            if (nectar != null) {
                NECTAR_P = nectar.p;
                NECTAR_I = nectar.i;
                NECTAR_D = nectar.d;
                NECTAR_F = nectar.f;
            }
            shooterPidfSeeded = true;
        }
        appliedPollenPidf = null;
        appliedNectarPidf = null;
        applyShooterPidfIfChanged();
    }

    /**
     * Writes the POLLEN_P.. / NECTAR_P.. gains to the shooters if they differ from what was last
     * written. Cheap (no hub traffic unless something changed), so call it every loop to pick up
     * live edits from Panels.
     *
     * @return true if any gains were written
     */
    public boolean applyShooterPidfIfChanged() {
        boolean changed = false;
        PIDFCoefficients pollen = getPollenShooterPidf();
        if (!samePidf(pollen, appliedPollenPidf) && writeShooterPidf(pollenShooter, pollen)) {
            appliedPollenPidf = pollen;
            changed = true;
        }
        PIDFCoefficients nectar = getNectarShooterPidf();
        if (!samePidf(nectar, appliedNectarPidf) && writeShooterPidf(nectarShooter, nectar)) {
            appliedNectarPidf = nectar;
            changed = true;
        }
        return changed;
    }

    /** Current pollen shooter gains (a new copy of POLLEN_P/I/D/F). */
    public static PIDFCoefficients getPollenShooterPidf() {
        return new PIDFCoefficients(POLLEN_P, POLLEN_I, POLLEN_D, POLLEN_F);
    }

    /** Current nectar shooter gains (a new copy of NECTAR_P/I/D/F). */
    public static PIDFCoefficients getNectarShooterPidf() {
        return new PIDFCoefficients(NECTAR_P, NECTAR_I, NECTAR_D, NECTAR_F);
    }

    /** Motor's current RUN_USING_ENCODER velocity gains, or null if it is not a DcMotorEx. */
    private static PIDFCoefficients readShooterPidf(DcMotor motor) {
        if (motor instanceof DcMotorEx) {
            return ((DcMotorEx) motor).getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        return null;
    }

    /** Writes {@code pidf} as the motor's RUN_USING_ENCODER velocity gains; false if not written. */
    private static boolean writeShooterPidf(DcMotor motor, PIDFCoefficients pidf) {
        if (pidf != null && motor instanceof DcMotorEx) {
            ((DcMotorEx) motor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(pidf));
            return true;
        }
        return false;
    }

    private static boolean samePidf(PIDFCoefficients a, PIDFCoefficients b) {
        if (a == null || b == null) {
            return a == b;
        }
        return a.p == b.p && a.i == b.i && a.d == b.d && a.f == b.f;
    }

    /** Moves the flower servo to {@code degrees} from its 0-degree start, clamped to its range. */
    public void setFlowerDegrees(double degrees) {
        if (flowerServo != null) {
            flowerServo.setPosition(Range.clip(
                    FLOWER_SERVO_START_POSITION + degrees / FLOWER_SERVO_FULL_RANGE_DEGREES, 0.0, 1.0));
        }
    }

    public void openFlower()  { setFlowerDegrees(FLOWER_SERVO_OPEN_DEGREES); }
    public void closeFlower() { setFlowerDegrees(0.0); }

    /**
     * Maps the flower servo and moves it to 0 degrees ({@link #FLOWER_SERVO_START_POSITION}).
     * Static so OpModes that don't use RobotHardware can call it too. Returns null (and does
     * nothing) if "flowerServo" is not in the configuration.
     */
    public static Servo initFlowerServo(HardwareMap hardwareMap) {
        try {
            Servo servo = hardwareMap.get(Servo.class, FLOWER_SERVO_NAME);
            servo.setPosition(FLOWER_SERVO_START_POSITION);
            return servo;
        } catch (Exception e) {
            return null;
        }
    }

    /**
     * Attaches the running OpMode so the blocking drive helpers ({@link #moveForward(double)}
     * etc.) can check {@code opModeIsActive()} and yield with {@code idle()}.
     */
    public void attach(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    /**
     * Sets a callback run on every iteration of the blocking drive/wait loops in this class, so
     * the OpMode can keep its telemetry and view toggle responsive during long drive legs.
     * Pass null to clear.
     */
    public void setLoopHook(Runnable hook) {
        this.loopHook = hook;
    }

    private boolean isActive() {
        return opMode == null || opMode.opModeIsActive();
    }

    private void tick() {
        if (loopHook != null) {
            loopHook.run();
        }
        if (opMode != null) {
            opMode.idle();
        }
    }

    /**
     * Blocks for {@code ms} milliseconds while the OpMode is active, running the loop hook every
     * iteration. Replacement for {@code sleep()} that keeps the Driver Hub responsive.
     */
    public void pause(long ms) {
        ElapsedTime timer = new ElapsedTime();
        while (isActive() && timer.milliseconds() < ms) {
            tick();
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

    /** Power the hub reports for the nectar shooter motor, in % (0-100). */
    public double getNectarShooterPowerPercent() {
        return nectarShooter != null ? nectarShooter.getPower() * 100.0 : 0;
    }

    /** IMU heading (yaw) in degrees, CCW positive; NaN if the IMU is not configured. */
    public double getHeadingDeg() {
        if (imu == null) {
            return Double.NaN;
        }
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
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

    public double getFrontLeftPower()  { return frontLeftDrive  != null ? frontLeftDrive.getPower()  : 0.0; }
    public double getFrontRightPower() { return frontRightDrive != null ? frontRightDrive.getPower() : 0.0; }
    public double getBackLeftPower()   { return backLeftDrive   != null ? backLeftDrive.getPower()   : 0.0; }
    public double getBackRightPower()  { return backRightDrive  != null ? backRightDrive.getPower()  : 0.0; }

    // --- Time-based drive legs (ramped), shared by every Autonomous ---

    /** Drives forward {@code distanceCm} using the time-based calibration. Blocks until done. */
    public void moveForward(double distanceCm) {
        driveStraight(distanceCm, DRIVE_SPEED);
    }

    /** Drives backward {@code distanceCm} using the time-based calibration. Blocks until done. */
    public void moveBackward(double distanceCm) {
        driveStraight(distanceCm, -DRIVE_SPEED);
    }

    /**
     * Drives forward {@code distanceCm} at DRIVE_SPEED + {@code extraPower} (clipped to 1.0).
     * Travel time assumes speed scales linearly with power (see {@link #driveStraightBoosted}).
     */
    public void moveForward(double distanceCm, double extraPower) {
        driveStraightBoosted(distanceCm, 1.0, extraPower);
    }

    /** Backward counterpart of {@link #moveForward(double, double)}. */
    public void moveBackward(double distanceCm, double extraPower) {
        driveStraightBoosted(distanceCm, -1.0, extraPower);
    }

    /** Strafes right {@code distanceCm} (positive strafe = right, per driveMecanum). Blocks. */
    public void moveRight(double distanceCm) {
        strafe(distanceCm, DRIVE_SPEED);
    }

    /** Strafes left {@code distanceCm} (negative strafe = left, per driveMecanum). Blocks. */
    public void moveLeft(double distanceCm) {
        strafe(distanceCm, -DRIVE_SPEED);
    }

    /** Turns left in place by approximately {@code degrees}, then settles 200 ms. */
    public void turnLeft(double degrees) {
        frontLeftDrive.setPower(-TURN_SPEED);
        frontRightDrive.setPower(TURN_SPEED);
        backLeftDrive.setPower(-TURN_SPEED);
        backRightDrive.setPower(TURN_SPEED);
        pause((long) ((degrees / 90.0) * TURN_SECONDS * 1000));
        stopDrive();
        pause(200);
    }

    /**
     * Faster left turn: power = TURN_SPEED + {@code extraPower} (clipped to 1.0). Turn time is
     * scaled by TURN_SPEED / power, assuming turn rate scales linearly with power (TURN_SECONDS
     * was only calibrated at TURN_SPEED, so re-tune {@code degrees} on the field).
     */
    public void turnLeft(double degrees, double extraPower) {
        double power = Range.clip(TURN_SPEED + extraPower, 0.0, 1.0);
        frontLeftDrive.setPower(-power);
        frontRightDrive.setPower(power);
        backLeftDrive.setPower(-power);
        backRightDrive.setPower(power);
        pause((long) ((degrees / 90.0) * TURN_SECONDS * (TURN_SPEED / power) * 1000));
        stopDrive();
        pause(200);
    }

    /** Turns right in place by approximately {@code degrees}, then settles 200 ms. */
    public void turnRight(double degrees) {
        frontLeftDrive.setPower(TURN_SPEED);
        frontRightDrive.setPower(-TURN_SPEED);
        backLeftDrive.setPower(TURN_SPEED);
        backRightDrive.setPower(-TURN_SPEED);
        pause((long) ((degrees / 90.0) * TURN_SECONDS * 1000));
        stopDrive();
        pause(200);
    }

    private long steadyStateMs(double distanceCm) {
        double timeSeconds = distanceCm / CM_PER_SECOND;
        return (long) ((timeSeconds * 1000) - RAMP_UP_TIME_MS - RAMP_DOWN_TIME_MS);
    }

    private void driveStraight(double distanceCm, double power) {
        // 1. Ramp up
        startMoving(power);
        // 2. Constant speed
        long steady = steadyStateMs(distanceCm);
        if (steady > 0) {
            pause(steady);
        }
        // 3. Ramp down
        stopMoving(power);
    }

    /**
     * Faster straight leg: power = DRIVE_SPEED + extraPower. The time calibration is scaled by
     * power / DRIVE_SPEED (CM_PER_SECOND was measured at DRIVE_SPEED only, so re-tune distances
     * on the field). Short legs that can't fit the full ramps get proportionally shorter ramps,
     * so a 30cm leg isn't stretched to a full second at high power.
     */
    private void driveStraightBoosted(double distanceCm, double direction, double extraPower) {
        double power = Range.clip(DRIVE_SPEED + extraPower, 0.0, 1.0);
        double cmPerSecond = CM_PER_SECOND * (power / DRIVE_SPEED);
        long totalMs = (long) (distanceCm / cmPerSecond * 1000);

        long rampUpMs = RAMP_UP_TIME_MS;
        long rampDownMs = RAMP_DOWN_TIME_MS;
        long rampTotalMs = rampUpMs + rampDownMs;
        if (totalMs < rampTotalMs) {
            rampUpMs = totalMs * RAMP_UP_TIME_MS / rampTotalMs;
            rampDownMs = totalMs - rampUpMs;
        }

        double signedPower = direction * power;
        startMoving(signedPower, rampUpMs);
        long steady = totalMs - rampUpMs - rampDownMs;
        if (steady > 0) {
            pause(steady);
        }
        stopMoving(signedPower, rampDownMs);
    }

    private void strafe(double distanceCm, double strafePower) {
        startStrafing(strafePower);
        long steady = steadyStateMs(distanceCm);
        if (steady > 0) {
            pause(steady);
        }
        stopStrafing(strafePower);
    }

    private void startMoving(double targetPower) {
        startMoving(targetPower, RAMP_UP_TIME_MS);
    }

    private void startMoving(double targetPower, long rampUpMs) {
        ElapsedTime rampTimer = new ElapsedTime();
        while (isActive() && rampTimer.milliseconds() < rampUpMs) {
            double ratio = rampTimer.milliseconds() / rampUpMs;
            setPowerWithSteer(targetPower * ratio, START_COMPENSATION * ratio);
            if (loopHook != null) loopHook.run();
        }
        setPowerWithSteer(targetPower, 0);
    }

    private void stopMoving(double startingPower) {
        stopMoving(startingPower, RAMP_DOWN_TIME_MS);
    }

    private void stopMoving(double startingPower, long rampDownMs) {
        ElapsedTime rampTimer = new ElapsedTime();
        while (isActive() && rampTimer.milliseconds() < rampDownMs) {
            double ratio = 1.0 - (rampTimer.milliseconds() / rampDownMs);
            setPowerWithSteer(startingPower * ratio, STOP_COMPENSATION * ratio);
            if (loopHook != null) loopHook.run();
        }
        stopDrive();
    }

    private void startStrafing(double targetStrafePower) {
        ElapsedTime rampTimer = new ElapsedTime();
        while (isActive() && rampTimer.milliseconds() < RAMP_UP_TIME_MS) {
            double ratio = rampTimer.milliseconds() / RAMP_UP_TIME_MS;
            driveMecanum(0.0, targetStrafePower * ratio, 0.0);
            if (loopHook != null) loopHook.run();
        }
        driveMecanum(0.0, targetStrafePower, 0.0);
    }

    private void stopStrafing(double startingPower) {
        ElapsedTime rampTimer = new ElapsedTime();
        while (isActive() && rampTimer.milliseconds() < RAMP_DOWN_TIME_MS) {
            double ratio = 1.0 - (rampTimer.milliseconds() / RAMP_DOWN_TIME_MS);
            driveMecanum(0.0, startingPower * ratio, 0.0);
            if (loopHook != null) loopHook.run();
        }
        stopDrive();
    }

    private void setPowerWithSteer(double power, double steer) {
        double leftPower = (power - steer) * LEFT_P_SCALE;
        double rightPower = (power + steer) * RIGHT_P_SCALE;

        frontLeftDrive.setPower(Range.clip(leftPower, -1.0, 1.0));
        frontRightDrive.setPower(Range.clip(rightPower, -1.0, 1.0));
        backLeftDrive.setPower(Range.clip(leftPower, -1.0, 1.0));
        backRightDrive.setPower(Range.clip(rightPower, -1.0, 1.0));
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

    public void startIntake() { setIntakePower(1.0); }
    public void stopIntake()  { setIntakePower(0.0); }

    /** Returns the intake (feederMotor) power, or 0.0 if the motor isn't present. */
    public double getIntakePower() {
        return feederMotor != null ? feederMotor.getPower() : 0.0;
    }

    public boolean isIntakePresent()      { return feederMotor != null; }
    public boolean isNectarGatePresent()  { return nectarFeederServo != null; }
    public boolean isPollenGatePresent()  { return pollenFeederServo != null; }
    public boolean isRampPresent()        { return rampServo != null; }

    // nectarFeederServo is a ranged (positional) servo spanning FEEDER_SERVO_FULL_RANGE_DEGREES degrees
    // of physical rotation across its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static double NECTAR_FEEDER_SERVO_FULL_RANGE_DEGREES = 300.0;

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

    /** Current nectarFeederServo angle in degrees (last-commanded position x full range). */
    public double getNectarGateDegrees() {
        return getFeederServoPosition() * NECTAR_FEEDER_SERVO_FULL_RANGE_DEGREES;
    }

    // --- Nectar gate positions (single source of truth for TeleOp and Autonomous) ---
    // Values from the master TeleOp: rests CLOSED at 1.0, R2 fully pressed = OPEN at 0.75.
    // Opening moves DOWN the position scale.
    // TODO: Calibrate NECTAR_GATE_DEGREES_PER_SECOND to the actual servo's spec.
    public static double NECTAR_GATE_CLOSED_POSITION = 1.0;
    public static double NECTAR_GATE_OPEN_POSITION = 0.75;
    public static double NECTAR_GATE_DEGREES_PER_SECOND = 300.0;
    // End-of-auto nudge: this many degrees further past open (same direction as opening), then back.
    public static double NECTAR_GATE_NUDGE_DEGREES = 25.0;

    // Derived values are methods (not fields) so they follow live edits of the values above.
    /** Travel between closed and open, in degrees. */
    public static double nectarGateOpenDegrees() {
        return Math.abs(NECTAR_GATE_CLOSED_POSITION - NECTAR_GATE_OPEN_POSITION)
                * NECTAR_FEEDER_SERVO_FULL_RANGE_DEGREES;
    }
    /** Estimated time for the gate to travel closed to open. */
    public static long nectarGateOpenDurationMs() {
        return (long) (nectarGateOpenDegrees() / NECTAR_GATE_DEGREES_PER_SECOND * 1000);
    }
    /** Gate position NECTAR_GATE_NUDGE_DEGREES past OPEN (same direction as opening). */
    public static double nectarGateNudgePosition() {
        return NECTAR_GATE_OPEN_POSITION
                + Math.signum(NECTAR_GATE_OPEN_POSITION - NECTAR_GATE_CLOSED_POSITION)
                * nectarFeederServoDegreesToPosition(NECTAR_GATE_NUDGE_DEGREES);
    }
    /** Estimated time for the gate to travel the nudge. */
    public static long nectarGateNudgeDurationMs() {
        return (long) (NECTAR_GATE_NUDGE_DEGREES / NECTAR_GATE_DEGREES_PER_SECOND * 1000);
    }

    public void openNectarGate()     { setFeederServoPosition(NECTAR_GATE_OPEN_POSITION); }
    public void closeNectarGate()    { setFeederServoPosition(NECTAR_GATE_CLOSED_POSITION); }
    public void nudgeNectarGateUp()  { setFeederServoPosition(nectarGateNudgePosition()); }
    public void restoreNectarGate()  { setFeederServoPosition(NECTAR_GATE_OPEN_POSITION); }

    /**
     * Sets the nectar gate partway between CLOSED (0.0) and OPEN (1.0), e.g. from an analog
     * trigger. The fraction is clamped to [0.0, 1.0].
     */
    public void setNectarGateOpenFraction(double fraction) {
        double f = Range.clip(fraction, 0.0, 1.0);
        setFeederServoPosition(NECTAR_GATE_CLOSED_POSITION
                + f * (NECTAR_GATE_OPEN_POSITION - NECTAR_GATE_CLOSED_POSITION));
    }

    // pollenFeederServo is a separate ranged (positional) gate servo, same style as nectarFeederServo
    // above, spanning POLLEN_FEEDER_SERVO_FULL_RANGE_DEGREES degrees of physical rotation across
    // its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static double POLLEN_FEEDER_SERVO_FULL_RANGE_DEGREES = 300.0;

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

    /** Current pollenFeederServo angle in degrees (last-commanded position x full range). */
    public double getPollenFeederDegrees() {
        return getPollenFeederServoPosition() * POLLEN_FEEDER_SERVO_FULL_RANGE_DEGREES;
    }

    // --- Pollen feeder positions (single source of truth for TeleOp and Autonomous) ---
    // Values from the master TeleOp: RESTING at 0.5, L2 fully pressed = PRESSED at 0.0.
    public static double POLLEN_FEEDER_RESTING_POSITION = 0.5;
    public static double POLLEN_FEEDER_PRESSED_POSITION = 0.0;

    public void pressPollenFeeder()   { setPollenFeederServoPosition(POLLEN_FEEDER_PRESSED_POSITION); }
    public void releasePollenFeeder() { setPollenFeederServoPosition(POLLEN_FEEDER_RESTING_POSITION); }

    /**
     * Sets the pollen feeder partway between RESTING (0.0) and PRESSED (1.0), e.g. from an
     * analog trigger. The fraction is clamped to [0.0, 1.0].
     */
    public void setPollenFeederPressFraction(double fraction) {
        double f = Range.clip(fraction, 0.0, 1.0);
        setPollenFeederServoPosition(POLLEN_FEEDER_RESTING_POSITION
                + f * (POLLEN_FEEDER_PRESSED_POSITION - POLLEN_FEEDER_RESTING_POSITION));
    }

    // rampFeederServo is a ranged (positional) servo spanning FEEDER_SERVO_FULL_RANGE_DEGREES degrees
    // of physical rotation across its full position range (0.0 = 0 degrees, 1.0 = full range).
    // TODO: Calibrate this value to the actual servo's physical range of motion.
    public static double RAMP_SERVO_FULL_RANGE_DEGREES = 300.0;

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

    /** Current rampServo angle in degrees (last-commanded position x full range). */
    public double getRampDegrees() {
        return getRampServoPosition() * RAMP_SERVO_FULL_RANGE_DEGREES;
    }

    // --- Ramp positions (single source of truth; values from the master TeleOp) ---
    public static double RAMP_STOWED_POSITION = 0.1;
    public static double RAMP_DEPLOYED_POSITION = 0.65;
    public static double RAMP_INIT_POSITION = 0.07;
    /**
     * Autonomous starting ramp position: 15 degrees further back than STOWED (away from
     * DEPLOYED). 0.1 - 15/300 = 0.05. Only used during auto INIT; "ramp up" mid-run is STOWED.
     */
    public static double RAMP_AUTO_START_BACK_DEGREES = 15.0;
    /** RAMP_STOWED_POSITION moved RAMP_AUTO_START_BACK_DEGREES back (a method so it follows edits). */
    public static double rampAutoStartPosition() {
        return RAMP_STOWED_POSITION - rampServoDegreesToPosition(RAMP_AUTO_START_BACK_DEGREES);
    }

    public void stowRamp()   { setRampServoPosition(RAMP_STOWED_POSITION); }
    public void deployRamp() { setRampServoPosition(RAMP_DEPLOYED_POSITION); }
    public void initRamp() { setRampServoPosition(RAMP_INIT_POSITION); }
    public void autoStartRamp() { setRampServoPosition(rampAutoStartPosition()); }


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

    /**
     * Hard cap: the pollen shooter is never "ready" (so autos never open the gate) while the
     * flywheel is above this speed, even if it is within tolerance of the target.
     */
    public static double POLLEN_SHOOTER_MAX_FIRE_RPM = 26.0;

    /**
     * Checks whether the pollen shooter flywheel has reached target speed within the specified
     * tolerance, and is not above {@link #POLLEN_SHOOTER_MAX_FIRE_RPM}.
     *
     * @param toleranceRPM Maximum allowed deviation from target RPM (default 3.0 RPM)
     * @return true if motor RPM is within tolerance of target RPM and at or below the hard cap
     */
    public boolean isPollenShooterReady(double toleranceRPM) {
        if (targetPollenShooterRPM <= 0) return false;
        double rpm = getPollenShooterRPM();
        return Math.abs(rpm - targetPollenShooterRPM) <= toleranceRPM
                && rpm <= POLLEN_SHOOTER_MAX_FIRE_RPM;
    }

    /** Checks whether the pollen shooter flywheel is within default tolerance (3.0 RPM) of target speed. */
    public boolean isPollenShooterReady() {
        return isPollenShooterReady(3.0);
    }

    /**
     * Blocks until the pollen shooter flywheel reaches its target speed
     * ({@link #isPollenShooterReady()}), running the loop hook every iteration. Speed based, NOT
     * time based: there is no timeout, it only returns early if the OpMode stops. Returns
     * immediately if the shooter is not commanded on or has no velocity encoder (speed cannot be
     * measured, so waiting would never end).
     *
     * @return true if the flywheel is at target speed
     */
    public boolean waitForPollenShooterReady() {
        if (!(pollenShooter instanceof DcMotorEx) || pollenShooterTicksPerRev <= 0
                || targetPollenShooterRPM <= 0) {
            return false;
        }
        while (isActive() && !isPollenShooterReady()) {
            tick();
        }
        return isPollenShooterReady();
    }

    /**
     * Stable-fire band half-width, RELATIVE to the target speed (which autos set to
     * {@link #DEFAULT_POLLEN_SHOOTER_RPM}): the band is target +/- this, so it follows any change
     * to the default. Same unit as DEFAULT_POLLEN_SHOOTER_RPM.
     */
    public static double POLLEN_STABLE_TOLERANCE_RPM = 0.2;

    /** How long the flywheel must stay continuously inside the stable band before firing. */
    public static long POLLEN_STABLE_SETTLE_MS = 300;

    /** True if the pollen shooter is within target +/- {@link #POLLEN_STABLE_TOLERANCE_RPM}. */
    public boolean isPollenShooterInStableBand() {
        if (targetPollenShooterRPM <= 0) return false;
        return Math.abs(getPollenShooterRPM() - targetPollenShooterRPM)
                <= POLLEN_STABLE_TOLERANCE_RPM;
    }

    /**
     * Fallback: the longest {@link #waitForPollenShooterStable()} waits before giving up (the
     * caller then fires anyway), so a flywheel that never settles cannot stall an auto.
     */
    public static long POLLEN_STABLE_MAX_WAIT_MS = 3000;

    /**
     * Blocks until the pollen shooter has stayed inside target +/- POLLEN_STABLE_TOLERANCE_RPM for
     * POLLEN_STABLE_SETTLE_MS without leaving (leaving the band, e.g. overshoot, restarts the
     * timer), running the loop hook every iteration. Gives up after POLLEN_STABLE_MAX_WAIT_MS or
     * if the OpMode stops. Returns immediately if the shooter is not commanded on or has no
     * velocity encoder.
     *
     * @return true if the flywheel settled at target speed, false on timeout / stop / no encoder
     */
    public boolean waitForPollenShooterStable() {
        if (!(pollenShooter instanceof DcMotorEx) || pollenShooterTicksPerRev <= 0
                || targetPollenShooterRPM <= 0) {
            return false;
        }
        ElapsedTime totalTimer = new ElapsedTime();
        ElapsedTime inBandTimer = new ElapsedTime();
        boolean wasInBand = false;
        while (isActive() && totalTimer.milliseconds() < POLLEN_STABLE_MAX_WAIT_MS) {
            boolean inBand = isPollenShooterInStableBand();
            if (inBand && !wasInBand) {
                inBandTimer.reset(); // just (re)entered the band
            }
            if (inBand && inBandTimer.milliseconds() >= POLLEN_STABLE_SETTLE_MS) {
                return true;
            }
            wasInBand = inBand;
            tick();
        }
        return false;
    }

    /** Returns the pollen shooter speed setting (same unit as {@link #DEFAULT_POLLEN_SHOOTER_RPM}). */
    public double getPollenShooterRPMSetting() {
        return pollenShooterRPMSetting;
    }

    /** Adjusts the pollen shooter speed setting by {@code delta} (never below 0). Does not command the motor. */
    public void adjustPollenShooterRPMSetting(double delta) {
        pollenShooterRPMSetting = Math.max(0.0, pollenShooterRPMSetting + delta);
    }

    public void startPollenShooter() { setTargetPollenShooterRPM(DEFAULT_POLLEN_SHOOTER_RPM); }
    public void stopPollenShooter()  { setTargetPollenShooterRPM(0.0); }

    /** Returns total revolutions recorded by the nectar shooter encoder. */
    public double getNectarShooterRevs() {
        return nectarShooterTicksPerRev > 0
                ? nectarShooter.getCurrentPosition() / nectarShooterTicksPerRev : 0;
    }

    /** Returns live speed of nectar shooter in RPM. */
    public double getNectarShooterRPM() {
        if (nectarShooter instanceof DcMotorEx && nectarShooterTicksPerRev > 0) {
            return ((DcMotorEx) nectarShooter).getVelocity() / nectarShooterTicksPerRev * 60.0;
        }
        return 0;
    }

    /**
     * Sets the target flywheel (nectar shooter) speed in RPM using closed-loop velocity control via DcMotorEx.
     *
     * @param targetRPM Desired motor speed in Revolutions Per Minute
     */
    public void setTargetNectarShooterRPM(double targetRPM) {
        this.targetNectarShooterRPM = targetRPM;
        if (nectarShooter instanceof DcMotorEx && nectarShooterTicksPerRev > 0) {
            double ticksPerSec = (targetRPM / 60.0) * nectarShooterTicksPerRev;
            ((DcMotorEx) nectarShooter).setVelocity(ticksPerSec);
        }
    }

    /** Returns the target flywheel (nectar shooter) speed in RPM. */
    public double getTargetNectarShooterRPM() {
        return targetNectarShooterRPM;
    }

    /** Returns the nectar shooter speed setting in RPM (always {@link #DEFAULT_NECTAR_SHOOTER_RPM}). */
    public double getNectarShooterRPMSetting() {
        return DEFAULT_NECTAR_SHOOTER_RPM;
    }

    /** Returns the nectar shooter speed used while the flower is open, in RPM. */
    public double getFlowerOpenNectarShooterRPMSetting() {
        return flowerOpenNectarShooterRPMSetting;
    }

    /**
     * Adjusts the flower-open nectar shooter speed by {@code delta} (never below 0). Does not
     * command the motor.
     */
    public void adjustFlowerOpenNectarShooterRPMSetting(double delta) {
        flowerOpenNectarShooterRPMSetting = Math.max(0.0, flowerOpenNectarShooterRPMSetting + delta);
    }

    /**
     * Checks whether the nectar shooter flywheel has reached target speed within tolerance.
     *
     * @param toleranceRPM Maximum allowed deviation in RPM (default 3.0 RPM)
     * @return true if motor RPM is within tolerance of target RPM
     */
    public boolean isNectarShooterReady(double toleranceRPM) {
        if (targetNectarShooterRPM <= 0) return false;
        return Math.abs(getNectarShooterRPM() - targetNectarShooterRPM) <= toleranceRPM;
    }

    /** Checks whether the nectar shooter flywheel is within default tolerance (3.0 RPM) of target speed. */
    public boolean isNectarShooterReady() {
        return isNectarShooterReady(3.0);
    }

    /** Checks whether BOTH pollen shooter AND nectar shooter flywheels are at target speed within tolerance. */
    public boolean areShootersReady() {
        return isPollenShooterReady() && isNectarShooterReady();
    }

    public void startNectarShooter() { setTargetNectarShooterRPM(DEFAULT_NECTAR_SHOOTER_RPM); }
    public void stopNectarShooter()  { setTargetNectarShooterRPM(0.0); }

    // --- Odometry ---

    public boolean isOdometryPresent() {
        return odometry != null;
    }

    /** Reads the Pinpoint over I2C. Call once per loop before the getters below. */
    public void updateOdometry() {
        if (odometry != null) {
            try {
                odometry.update();
            } catch (Exception e) {
                // Keep the last reading rather than crash the OpMode.
            }
        }
    }

    /** True once the Pinpoint has calibrated and sees both pods. */
    public boolean isOdometryReady() {
        return odometry != null
                && odometry.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** Pinpoint status (READY, CALIBRATING, FAULT_...) or null if not configured. */
    public GoBildaPinpointDriver.DeviceStatus getOdometryStatus() {
        return odometry != null ? odometry.getDeviceStatus() : null;
    }

    /** Odometry X (cm, + = physical forward at the last reset); NaN if not configured. */
    public double getOdometryXCm() {
        return odometry != null ? odometry.getPosX(DistanceUnit.CM) : Double.NaN;
    }

    /** Odometry Y (cm, + = physical left at the last reset); NaN if not configured. */
    public double getOdometryYCm() {
        return odometry != null ? odometry.getPosY(DistanceUnit.CM) : Double.NaN;
    }

    /** Odometry heading (deg, CCW +); NaN if not configured. */
    public double getOdometryHeadingDeg() {
        return odometry != null ? odometry.getHeading(AngleUnit.DEGREES) : Double.NaN;
    }
}
