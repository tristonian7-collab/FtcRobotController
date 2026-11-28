package org.firstinspires.ftc.teamcode.telemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotHardware;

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
        telemetry.addData("Shooter", "target %.0f RPM | actual %.1f RPM",
                robot.getTargetShooterRPM(), robot.getMotorRPM());
        telemetry.addData("Nectar Gate", robot.isNectarGatePresent()
                ? describeNectarGate(robot.getFeederServoPosition()) : "NOT FOUND");
        telemetry.addData("Pollen Gate", robot.isPollenGatePresent()
                ? describePollenGate(robot.getPollenFeederServoPosition()) : "NOT FOUND");
        telemetry.addData("Ramp Servo", robot.isRampPresent()
                ? String.format(Locale.US, "%.2f", robot.getRampServoPosition()) : "NOT FOUND");
        telemetry.addData("Intake", robot.isIntakePresent()
                ? String.format(Locale.US, "%.2f", robot.getIntakePower()) : "NOT FOUND");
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

    private static String describeNectarGate(double position) {
        String label = "";
        if (near(position, RobotHardware.NECTAR_GATE_CLOSED_POSITION)) label = " (CLOSED)";
        else if (near(position, RobotHardware.NECTAR_GATE_OPEN_POSITION)) label = " (OPEN)";
        else if (near(position, RobotHardware.NECTAR_GATE_NUDGE_POSITION)) label = " (NUDGED UP)";
        return String.format(Locale.US, "%.2f%s", position, label);
    }

    private static String describePollenGate(double position) {
        String label = "";
        if (near(position, RobotHardware.POLLEN_FEEDER_RESTING_POSITION)) label = " (RESTING)";
        else if (near(position, RobotHardware.POLLEN_FEEDER_PRESSED_POSITION)) label = " (PRESSED)";
        return String.format(Locale.US, "%.2f%s", position, label);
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
