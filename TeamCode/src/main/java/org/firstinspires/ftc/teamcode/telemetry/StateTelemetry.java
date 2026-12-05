package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

import java.util.Locale;

/** STATE view: formats {@link RobotHardware} getters. The only place robot state is formatted. */
public class StateTelemetry implements TelemetryView {

    private static final double POSITION_EPSILON = 0.005;

    private final RobotHardware robot;

    public StateTelemetry(RobotHardware robot) {
        this.robot = robot;
    }

    @Override
    public void render(Telemetry telemetry) {
        if (robot == null) {
            telemetry.addLine("STATE: no robot hardware");
            return;
        }
        // All three values are in the same unit as DEFAULT_POLLEN_SHOOTER_RPM (Actual is converted
        // back with the same pollenShooterTicksPerRev used to command the motor).
        telemetry.addData("PollenShooter(Config/Target/Actual)", "%.1f -> %.1f -> %.1f",
                robot.getPollenShooterRPMSetting(), robot.getTargetPollenShooterRPM(),
                robot.getPollenShooterRPM());
        // Nectar shooter is open loop: all three values are % power (Actual = power the hub reports).
        telemetry.addData("NectarShooter(Config/Target/Actual)", "%.1f%% -> %.1f%% -> %.1f%%",
                robot.getNectarShooterPowerPercentSetting(), robot.getTargetNectarShooterPowerPercent(),
                robot.getNectarShooterPowerPercent());
        telemetry.addData("Nectar Gate", robot.isNectarGatePresent()
                ? describeNectarGate(robot.getFeederServoPosition(), robot.getNectarGateDegrees()) : "NOT FOUND");
        telemetry.addData("Pollen Gate", robot.isPollenGatePresent()
                ? describePollenGate(robot.getPollenFeederServoPosition(), robot.getPollenFeederDegrees()) : "NOT FOUND");
        telemetry.addData("Ramp Servo", robot.isRampPresent()
                ? describeRamp(robot.getRampServoPosition(), robot.getRampDegrees()) : "NOT FOUND");
        telemetry.addData("Intake", robot.isIntakePresent()
                ? describeIntake(robot.getIntakePower()) : "NOT FOUND");
        telemetry.addData("Drive FL/FR", "%+.2f | %+.2f",
                robot.getFrontLeftPower(), robot.getFrontRightPower());
        telemetry.addData("Drive BL/BR", "%+.2f | %+.2f",
                robot.getBackLeftPower(), robot.getBackRightPower());
        telemetry.addData("Status Light", robot.isStatusLightPresent()
                ? describeLight(robot.getStatusLightPosition()) : "NOT FOUND");
    }

    private static boolean near(double a, double b) {
        return Math.abs(a - b) < POSITION_EPSILON;
    }

    /** Formats a named servo state with its live angle, e.g. "CLOSED (300°)". */
    private static String withAngle(String label, double degrees) {
        return String.format(Locale.US, "%s (%.0f\u00B0)", label, degrees);
    }

    private static String describeNectarGate(double position, double degrees) {
        String label;
        if (near(position, RobotHardware.NECTAR_GATE_CLOSED_POSITION)) label = "CLOSED";
        else if (near(position, RobotHardware.NECTAR_GATE_OPEN_POSITION)) label = "OPEN";
        else if (near(position, RobotHardware.NECTAR_GATE_NUDGE_POSITION)) label = "NUDGED";
        else label = "PARTIAL";
        return withAngle(label, degrees);
    }

    private static String describePollenGate(double position, double degrees) {
        String label;
        if (near(position, RobotHardware.POLLEN_FEEDER_RESTING_POSITION)) label = "CLOSED";
        else if (near(position, RobotHardware.POLLEN_FEEDER_PRESSED_POSITION)) label = "OPEN";
        else label = "PARTIAL";
        return withAngle(label, degrees);
    }

    private static String describeRamp(double position, double degrees) {
        String label;
        if (near(position, RobotHardware.RAMP_STOWED_POSITION)) label = "CLOSED";
        else if (near(position, RobotHardware.RAMP_DEPLOYED_POSITION)) label = "OPEN";
        else label = "PARTIAL";
        return withAngle(label, degrees);
    }

    /** e.g. "ON (1.00)" / "OFF (0.00)". */
    private static String describeIntake(double power) {
        return String.format(Locale.US, "%s (%.2f)", Math.abs(power) > 1e-3 ? "ON" : "OFF", power);
    }

    private static String describeLight(double position) {
        if (Double.isNaN(position)) return "not set";
        String label;
        if (near(position, RobotHardware.STATUS_LIGHT_GREEN)) label = "GREEN";
        else if (near(position, RobotHardware.STATUS_LIGHT_RED)) label = "RED";
        else if (near(position, RobotHardware.STATUS_LIGHT_WHITE)) label = "WHITE";
        else label = "custom";
        return String.format(Locale.US, "%s (%.3f)", label, position);
    }
}
