package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@TeleOp
public class ServoTester extends LinearOpMode {

    public static double flowerPos = 0.5, latchPos = 0.5, hoodPos = 0.9;

    public void runOpMode() throws InterruptedException {
        final Servo rightFlowerServo, latchServo, hoodServo;
        rightFlowerServo = hardwareMap.get(Servo.class, "rightFlower");
        latchServo = hardwareMap.get(Servo.class, "latch");
        hoodServo = hardwareMap.get(Servo.class, "hood");
        waitForStart();


        while(opModeIsActive()){
            latchServo.setPosition(latchPos);
            rightFlowerServo.setPosition(flowerPos);
            hoodServo.setPosition(hoodPos);
        }
    }

}
