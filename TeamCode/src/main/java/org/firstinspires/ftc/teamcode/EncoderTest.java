package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

//@TeleOp
public class EncoderTest extends OpMode {
    RobotHardware test = new RobotHardware();

    @Override
    public void init() {
        test.init(hardwareMap);
    }

    @Override
    public void loop() {
        test.setTargetPollenShooterRPM(RobotHardware.DEFAULT_POLLEN_SHOOTER_RPM);
        telemetry.addData("Target RPM", test.getTargetPollenShooterRPM());
        telemetry.addData("Motor Revs", test.getPollenShooterRevs());
        telemetry.addData("Motor RPM", test.getPollenShooterRPM());
    }
}
