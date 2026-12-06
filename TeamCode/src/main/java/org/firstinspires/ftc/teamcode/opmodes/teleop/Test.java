package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class Test extends OpMode {
    Servo latchServo;
    Servo flowerServo;
    DcMotorEx shooter1;
    DcMotorEx intake, transfer;
    double speed;

    @Override
    public void init() {
        latchServo = hardwareMap.get(Servo.class, "latch");
        flowerServo = hardwareMap.get(Servo.class, "rightFlower");
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
    }

    @Override
    public void loop() {
        if (gamepad1.left_trigger_pressed) {
            intake.setPower(1);
            transfer.setPower(1);
        } else if (gamepad1.right_trigger_pressed) {
            intake.setPower(-1);
            transfer.setPower(-1);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad1.aWasPressed()) {
            if (latchServo.getPosition() == 0.1) {
                latchServo.setPosition(0.3);
            } else {
                latchServo.setPosition(0.1);
            }
        }

        if (gamepad1.xWasPressed()) {
            if (flowerServo.getPosition() == 0.3) {
                flowerServo.setPosition(0.8);
            } else {
                flowerServo.setPosition(0.3);
            }
        }

        shooter1.setPower(-gamepad1.left_stick_y);

        telemetry.addData("speed", shooter1.getVelocity() / 7.0);
        telemetry.update();
    }
}
