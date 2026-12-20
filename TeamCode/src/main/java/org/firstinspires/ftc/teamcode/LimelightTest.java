package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {
    Limelight3A limelight;

    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100); // This sets how often we ask Limelight for data (100 times per second)
        limelight.start(); // This tells Limelight to start looking!

        telemetry.addData("Status", "Limelight Initialized. Waiting for Start.");
        telemetry.update();

        // Run during INIT phase so camera stream and telemetry are active before pressing Play
        while (!isStarted() && !isStopRequested()) {
            LLStatus status = limelight.getStatus();
            if (status != null) {
                telemetry.addData("LL Status", "FPS: %d, Pipeline: %d", (int)status.getFps(), status.getPipelineIndex());
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                telemetry.addData("Target X (tx)", result.getTx());
                telemetry.addData("Target Y (ty)", result.getTy());
            } else {
                telemetry.addData("Limelight", "No target");
            }
            telemetry.update();
            sleep(20);
        }

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                telemetry.addData("Target X (tx)", result.getTx());
                telemetry.addData("Target Y (ty)", result.getTy());
            } else {
                telemetry.addData("Limelight", "No target");
            }
            telemetry.update();
        }

        limelight.stop();
    }
}
