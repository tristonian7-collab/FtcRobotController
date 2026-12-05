package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.hardware.RobotVision;
import org.firstinspires.ftc.teamcode.telemetry.CommandLog;
import org.firstinspires.ftc.teamcode.telemetry.RobotTelemetry;

import java.util.Locale;

/**
 * Driver TeleOp. All Driver Hub output goes through {@link RobotTelemetry}; D-pad Right/Left
 * cycle the STATE / COMMANDS / CONTROLLER / VISION views in both INIT and RUN.
 * <p>
 * Controls (gamepad 1):
 * <ul>
 *   <li>Left stick: drive / strafe. Right stick X: turn.</li>
 *   <li>R1 (hold): intake on.</li>
 *   <li>R2 (analog): nectar gate, CLOSED at rest to OPEN at full press.</li>
 *   <li>L2 (analog): pollen feeder, RESTING at rest to PRESSED at full press.</li>
 *   <li>Circle (press): toggle ramp STOWED / DEPLOYED.</li>
 *   <li>D-pad Up / Down (INIT only): nectar shooter speed setting +/- 0.5 (same unit as
 *       {@link RobotHardware#DEFAULT_NECTAR_SHOOTER_POWER_PERCENT}, in % power); used as the nectar shooter power
 *       once running.</li>
 * </ul>
 * Servo positions live in {@link RobotHardware}; other tuning values are declared as locals
 * right next to the code that uses them.
 */
@TeleOp(name = "MecanumStraferChassis", group = "Drive")
public class MecanumStraferChassis extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final RobotVision vision = new RobotVision();

    // Speed multiplier (1.0 = 100% full speed capacity)
    private double maxDrivePower = 1.0;
    // Turn-only multiplier for the right stick (auto turns at ~0.3)
    private double maxTurnPower = 0.8;

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        vision.init(hardwareMap, /* enableLiveView = */ true);

        RobotTelemetry ui = new RobotTelemetry(telemetry, gamepad1, robot, vision);
        CommandLog log = ui.commands();

        robot.closeNectarGate();
        robot.releasePollenFeeder();
        robot.stowRamp();
        if (!vision.isCameraAvailable()) {
            log.add("Vision init failed");
        }

        // Cycle the status light while waiting at INIT so it's obvious the light is wired
        // (purely cosmetic/diagnostic).
        double[] initCyclePositions = {
                0.0,
                0.2,
                RobotHardware.STATUS_LIGHT_RED,
                0.4,
                0.6,
                RobotHardware.STATUS_LIGHT_GREEN,
                0.8,
                1.0,
        };
        double initCycleSecondsPerColor = 0.5;
        ui.setHeader("Chassis INIT: cycling status light. Ready to drive!");
        ElapsedTime initColorTimer = new ElapsedTime();
        int initColorIndex = 0;
        // D-pad Up/Down adjust the nectar shooter speed setting during INIT (motor is not run here).
        double nectarShooterSettingStep = 0.5;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        while (!isStarted() && !isStopRequested()) {
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;
            if (dpadUp && !lastDpadUp) {
                robot.adjustNectarShooterPowerPercentSetting(nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Nectar shooter setting %.1f%%",
                        robot.getNectarShooterPowerPercentSetting()));
            }
            if (dpadDown && !lastDpadDown) {
                robot.adjustNectarShooterPowerPercentSetting(-nectarShooterSettingStep);
                log.add(String.format(Locale.US, "Nectar shooter setting %.1f%%",
                        robot.getNectarShooterPowerPercentSetting()));
            }
            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            if (initColorTimer.seconds() >= initCycleSecondsPerColor) {
                initColorIndex = (initColorIndex + 1) % initCyclePositions.length;
                initColorTimer.reset();
            }
            robot.setStatusLightColor(initCyclePositions[initColorIndex]);
            robot.closeNectarGate();
            robot.releasePollenFeeder();
            robot.stowRamp();

            vision.update();
            ui.update();
        }

        waitForStart();
        robot.setStatusLightWhite();
        ui.setHeader("Chassis RUNNING");

        // Edge-detection state for command logging (log transitions only, not every loop).
        boolean lastIntakeOn = false;
        boolean lastNectarOpening = false;
        boolean lastPollenPressing = false;
        boolean lastCircle = false;
        boolean rampDeployed = false;
        double lastLightPwm = RobotHardware.STATUS_LIGHT_WHITE;

        while (opModeIsActive()) {
            vision.update();

            // 1. Joystick inputs (invert left_stick_y: up reads negative)
            double forward = -gamepad1.left_stick_y * maxDrivePower;
            double strafe  =  gamepad1.left_stick_x * maxDrivePower;
            double turn    =  gamepad1.right_stick_x * maxTurnPower;
            robot.driveMecanum(forward, strafe, turn);

            // 2. Intake: R1 held
            boolean intakeOn = gamepad1.right_bumper;
            if (intakeOn) {
                robot.startIntake();
            } else {
                robot.stopIntake();
            }
            if (intakeOn != lastIntakeOn) {
                log.add(intakeOn ? "Intake ON" : "Intake OFF");
                lastIntakeOn = intakeOn;
            }

            // Triggers below this are treated as released.
            double triggerDeadband = 0.05;

            // 3. Nectar gate: R2 analog, CLOSED at rest -> OPEN at full press
            boolean nectarOpening = gamepad1.right_trigger > triggerDeadband;
            if (nectarOpening) {
                robot.setNectarGateOpenFraction(gamepad1.right_trigger);
            } else {
                robot.closeNectarGate();
            }
            if (nectarOpening != lastNectarOpening) {
                log.add(nectarOpening ? "Nectar gate OPENING" : "Nectar gate CLOSED");
                lastNectarOpening = nectarOpening;
            }

            // 4. Pollen feeder: L2 analog, RESTING at rest -> PRESSED at full press
            boolean pollenPressing = gamepad1.left_trigger > triggerDeadband;
            if (pollenPressing) {
                robot.setPollenFeederPressFraction(gamepad1.left_trigger);
            } else {
                robot.releasePollenFeeder();
            }
            if (pollenPressing != lastPollenPressing) {
                log.add(pollenPressing ? "Pollen feeder PRESSING" : "Pollen feeder RELEASED");
                lastPollenPressing = pollenPressing;
            }

            // 5. Ramp: Circle toggles STOWED / DEPLOYED
            boolean circle = gamepad1.circle;
            if (circle && !lastCircle) {
                rampDeployed = !rampDeployed;
                log.add(rampDeployed ? "Ramp DEPLOYED" : "Ramp STOWED");
            }
            lastCircle = circle;
            if (rampDeployed) {
                robot.deployRamp();
            } else {
                robot.stowRamp();
            }

            robot.setTargetPollenShooterRPM(robot.getPollenShooterRPMSetting());
            robot.setNectarShooterPowerPercent(robot.getNectarShooterPowerPercentSetting());

            // 6. Status light tracks the firing position (touching the hive wall).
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
