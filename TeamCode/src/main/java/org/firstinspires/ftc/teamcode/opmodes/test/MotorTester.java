package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class MotorTester extends LinearOpMode {

    public static double speed;

    public void runOpMode() throws InterruptedException {
        final DcMotorEx motor;
        final DcMotorEx motor1;
        final DcMotorEx motor2;
        motor = hardwareMap.get(DcMotorEx.class, "m1");
        motor1 = hardwareMap.get(DcMotorEx.class, "m2");
        motor2= hardwareMap.get(DcMotorEx.class, "m3");
        waitForStart();

        while(opModeIsActive()){
            speed = -gamepad1.left_stick_y;
            motor.setPower(speed);
            motor1.setPower(-speed);

            if(gamepad1.left_trigger_pressed) {
                motor2.setPower(1);
            } else if (gamepad1.right_trigger_pressed) {
                motor2.setPower(-1);
            }
            else {
                motor2.setPower(0);
            }
            telemetry.addData("Motor Power", motor.getPower());
            telemetry.update();
        }
    }
}
