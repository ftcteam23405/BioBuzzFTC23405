package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
@TeleOp
public class ServoTest extends OpMode {
    double pos = 0;
    Servo servo, servo1;
    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "s");
    }

    @Override
    public void loop() {
        if (gamepad1.xWasPressed()) {
            pos += 0.1;
        }
        else if (gamepad1.yWasPressed()) {
            pos -= 0.1;
        }
        if (gamepad1.a) {
            servo.setPosition(pos);
        }
        telemetry.addData("pos", pos);
        telemetry.update();
        
    }
}
