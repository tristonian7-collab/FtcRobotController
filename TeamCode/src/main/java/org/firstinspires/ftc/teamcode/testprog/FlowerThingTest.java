package org.firstinspires.ftc.teamcode.testprog;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hardware.RobotHardware;

//@TeleOp(name = "Flower Thing Test")
public class FlowerThingTest extends LinearOpMode {

    public CRServo CRServo1 = null;
    public Servo Servo1 = null;
    public Servo Servo2 = null;

    public double CRServo1Variable = 1;
    public double Servo1Variable = 1;
    public double Servo2Variable = 1;

    public void setCRServo1Power(double power) {
        if (CRServo1 != null) {
            CRServo1.setPower(power);
        }
    }
    public void setServo1Postion(double position) {
        if (Servo1 != null) {
            Servo1.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    public void setServo2Postion(double position) {
        if (Servo2 != null) {
            Servo2.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    @Override
    public void runOpMode() {
        RobotHardware.initFlowerServo(hardwareMap); // flower servo to 0 degrees

        CRServo1 = hardwareMap.get(CRServo.class, "CRServo1");
        Servo1 = hardwareMap.get(Servo.class, "Servo1");
        Servo2 = hardwareMap.get(Servo.class, "Servo2");

        CRServo1.setDirection(CRServo.Direction.FORWARD);
        Servo1.setDirection(Servo.Direction.FORWARD);
        Servo2.setDirection(Servo.Direction.FORWARD);

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad2.square || gamepad1.square) {
                setCRServo1Power(CRServo1Variable);
                setServo2Postion(Servo2Variable);
            }
            if (gamepad2.triangle || gamepad1.triangle) {
                setServo1Postion(Servo1Variable);
            }
        }
    }
}