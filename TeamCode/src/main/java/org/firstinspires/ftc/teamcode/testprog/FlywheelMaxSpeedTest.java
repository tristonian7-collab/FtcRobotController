package org.firstinspires.ftc.teamcode.testprog;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

/**
 * Measures each flywheel's true max speed for the velocity F gain.
 * <p>
 * Runs BOTH shooters at full power (1.0) in RUN_WITHOUT_ENCODER (no PIDF), reads their speed in
 * encoder ticks/sec, and shows F = 32767 / maxTicksPerSec. Use a freshly charged battery.
 * <p>
 * Controls (gamepad 1): A = spin, B = stop, X = reset the max readings.
 * Wait a few seconds after pressing A so the wheels reach full speed, then read "steady"
 * (averaged) rather than "peak" (a single noisy sample can read high).
 * Copy the F values into RobotHardware.NECTAR_F / POLLEN_F.
 */
//@TeleOp(name = "Flywheel Max Speed Test", group = "Test")
public class FlywheelMaxSpeedTest extends LinearOpMode {

    /** Max signed 16-bit output of the REV hub velocity controller. */
    private static final double F_NUMERATOR = 32767.0;
    /** Smoothing for the "steady" reading (0..1, higher = slower but steadier). */
    private static final double SMOOTHING = 0.9;

    @Override
    public void runOpMode() {
        RobotHardware robot = new RobotHardware();
        robot.init(hardwareMap);

        DcMotorEx nectar = (DcMotorEx) robot.nectarShooter;
        DcMotorEx pollen = (DcMotorEx) robot.pollenShooter;
        // Override init()'s RUN_USING_ENCODER: raw power, no velocity PIDF.
        nectar.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollen.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectar.setPower(0);
        pollen.setPower(0);

        telemetry.addLine("Both flywheels will spin at FULL power.");
        telemetry.addLine("After START: A = spin, B = stop, X = reset max.");
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.update();

        waitForStart();

        boolean running = false;
        double nectarPeak = 0, pollenPeak = 0;
        double nectarSteady = 0, pollenSteady = 0;
        double nectarBestSteady = 0, pollenBestSteady = 0;

        while (opModeIsActive()) {
            if (gamepad1.a) running = true;
            if (gamepad1.b) running = false;
            if (gamepad1.x) {
                nectarPeak = pollenPeak = 0;
                nectarBestSteady = pollenBestSteady = 0;
            }

            double power = running ? 1.0 : 0.0;
            nectar.setPower(power);
            pollen.setPower(power);

            // Ticks/sec; abs() so motor direction doesn't matter.
            double nectarV = Math.abs(nectar.getVelocity());
            double pollenV = Math.abs(pollen.getVelocity());
            nectarSteady = SMOOTHING * nectarSteady + (1 - SMOOTHING) * nectarV;
            pollenSteady = SMOOTHING * pollenSteady + (1 - SMOOTHING) * pollenV;
            if (running) {
                nectarPeak = Math.max(nectarPeak, nectarV);
                pollenPeak = Math.max(pollenPeak, pollenV);
                nectarBestSteady = Math.max(nectarBestSteady, nectarSteady);
                pollenBestSteady = Math.max(pollenBestSteady, pollenSteady);
            }

            telemetry.addData("State", running ? "SPINNING (B to stop)" : "stopped (A to spin)");
            telemetry.addData("Battery", "%.2f V", batteryVoltage());
            telemetry.addLine();
            telemetry.addLine("--- Nectar (ticks/sec) ---");
            telemetry.addData("now / steady", "%.0f / %.0f", nectarV, nectarSteady);
            telemetry.addData("max steady / peak", "%.0f / %.0f", nectarBestSteady, nectarPeak);
            telemetry.addData("NECTAR_F", "%.3f", fFor(nectarBestSteady));
            telemetry.addLine();
            telemetry.addLine("--- Pollen (ticks/sec) ---");
            telemetry.addData("now / steady", "%.0f / %.0f", pollenV, pollenSteady);
            telemetry.addData("max steady / peak", "%.0f / %.0f", pollenBestSteady, pollenPeak);
            telemetry.addData("POLLEN_F", "%.3f", fFor(pollenBestSteady));
            telemetry.update();
        }

        nectar.setPower(0);
        pollen.setPower(0);
    }

    private static double fFor(double maxTicksPerSec) {
        return maxTicksPerSec > 0 ? F_NUMERATOR / maxTicksPerSec : 0.0;
    }

    private double batteryVoltage() {
        double best = 0;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > best) best = v;
        }
        return best;
    }
}
