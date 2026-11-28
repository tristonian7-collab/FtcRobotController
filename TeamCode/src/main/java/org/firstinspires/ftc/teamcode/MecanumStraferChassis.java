package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

/**
 * Driver TeleOp. All Driver Hub output goes through {@link RobotTelemetry}; R1/L1 cycle the
 * STATE / COMMANDS / CONTROLLER / VISION views in both INIT and RUN.
 */
@TeleOp(name = "MecanumStraferChassis", group = "Drive")
public class MecanumStraferChassis extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();

    // Speed multiplier (1.0 = 100% full speed capacity)
    private double maxDrivePower = 1.0;

    // --- Status Light INIT color cycle (purely cosmetic/diagnostic) ---
    private static final double[] INIT_CYCLE_POSITIONS = {
            0.0,
            0.2,
            RobotHardware.STATUS_LIGHT_RED,
            0.4,
            0.6,
            RobotHardware.STATUS_LIGHT_GREEN,
            0.8,
            1.0,
    };
    private static final double INIT_CYCLE_SECONDS_PER_COLOR = 0.5;

    // --- Gate Servo Momentary Hold Controls (Triangle = nectarFeederServo, Square = pollenFeederServo) ---
    // Both are positional servos commanded every loop based on whether the button is held.
    private static final double NECTAR_FEEDER_DEFAULT_PWM = 0.4;
    private static final double NECTAR_FEEDER_PRESSED_PWM = 0.8;

    private static final double POLLEN_FEEDER_DEFAULT_PWM = 0.4;
    private static final double POLLEN_FEEDER_PRESSED_PWM = 0.1;

    private static final double INTAKE_DEADBAND = 0.05;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        RobotTelemetry ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        CommandLog log = ui.commands();

        robot.setFeederServoPosition(NECTAR_FEEDER_DEFAULT_PWM);
        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // Cycle the status light while waiting at INIT so it's obvious the light is wired.
        ui.setHeader("Chassis INIT: cycling status light. Ready to drive!");
        ElapsedTime initColorTimer = new ElapsedTime();
        int initColorIndex = 0;
        while (!isStarted() && !isStopRequested()) {
            if (initColorTimer.seconds() >= INIT_CYCLE_SECONDS_PER_COLOR) {
                initColorIndex = (initColorIndex + 1) % INIT_CYCLE_POSITIONS.length;
                initColorTimer.reset();
            }
            robot.setStatusLightColor(INIT_CYCLE_POSITIONS[initColorIndex]);
            robot.setFeederServoPosition(NECTAR_FEEDER_DEFAULT_PWM);

            vision.update();
            ui.update();
        }

        waitForStart();
        robot.setStatusLightWhite();
        ui.setHeader("Chassis RUNNING");

        // Edge-detection state for command logging (log transitions only, not every loop).
        boolean lastTriangle = false;
        boolean lastSquare = false;
        boolean lastIntakeOn = false;
        double lastLightPwm = RobotHardware.STATUS_LIGHT_WHITE;

        while (opModeIsActive()) {
            vision.update();

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxDrivePower;
            robot.driveMecanum(forward, strafe, turn);

            // 2. Intake on R2
            double intakePower = gamepad1.right_trigger;
            robot.setIntakePower(intakePower);
            boolean intakeOn = intakePower > INTAKE_DEADBAND;
            if (intakeOn != lastIntakeOn) {
                if (intakeOn) {
                    log.add("Intake ON (%.2f)", intakePower);
                } else {
                    log.add("Intake OFF");
                }
                lastIntakeOn = intakeOn;
            }

            // 3. Nectar gate: L2 analog override, else Triangle momentary
            boolean trianglePressed = gamepad1.triangle;
            if (trianglePressed != lastTriangle) {
                log.add(trianglePressed ? "Nectar gate OPEN" : "Nectar gate CLOSED");
                lastTriangle = trianglePressed;
            }
            double nectarFeederServoPosition;
            if (gamepad1.left_trigger > 0.05) {
                nectarFeederServoPosition = gamepad1.left_trigger;
            } else {
                nectarFeederServoPosition = trianglePressed ? NECTAR_FEEDER_PRESSED_PWM : NECTAR_FEEDER_DEFAULT_PWM;
            }
            robot.setFeederServoPosition(nectarFeederServoPosition);

            // 4. Pollen feeder: Square momentary
            boolean squarePressed = gamepad1.square;
            if (squarePressed != lastSquare) {
                log.add(squarePressed ? "Pollen feeder PRESSED" : "Pollen feeder RELEASED");
                lastSquare = squarePressed;
            }
            robot.setPollenFeederServoPosition(squarePressed ? POLLEN_FEEDER_PRESSED_PWM : POLLEN_FEEDER_DEFAULT_PWM);

            robot.setTargetShooterRPM(RobotHardware.DEFAULT_SHOOTER_RPM);

            // 5. Status light tracks the firing position (touching the hive wall).
            double lightPwm;
            String lightReason;
            if (vision.isAtFiringPosition()) {
                lightPwm = RobotHardware.STATUS_LIGHT_GREEN;
                lightReason = "Light GREEN (at firing position)";
            } else if (vision.isCalibrated() && vision.isHiveSeen()) {
                lightPwm = RobotHardware.STATUS_LIGHT_RED;
                lightReason = "Light RED (hive in view, not at firing position)";
            } else {
                lightPwm = RobotHardware.STATUS_LIGHT_WHITE;
                lightReason = "Light WHITE (no hive / not calibrated)";
            }
            if (lightPwm != lastLightPwm) {
                log.add(lightReason);
                lastLightPwm = lightPwm;
            }
            robot.setStatusLightColor(lightPwm);

            ui.update();
        }

        vision.close();
    }
}
