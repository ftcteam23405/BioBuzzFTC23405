package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@TeleOp
public class ServoTester extends LinearOpMode {

    public static double flowerPos = 0.5, latchPos = 0.5, hoodPos = 0.9, turretPos = 0;

    public void runOpMode() throws InterruptedException {
        final Servo rightFlowerServo, latchServo, hoodServo, turret1, turret2;
        rightFlowerServo = hardwareMap.get(Servo.class, "rightFlower");
        latchServo = hardwareMap.get(Servo.class, "latch");
        hoodServo = hardwareMap.get(Servo.class, "hood");
        turret1 = hardwareMap.get(Servo.class, "turret1");
        turret2 = hardwareMap.get(Servo.class, "turret2");
        waitForStart();


        while(opModeIsActive()){
            latchServo.setPosition(latchPos);
            rightFlowerServo.setPosition(flowerPos);
            turret1.setPosition(turretPos);
            turret2.setPosition(turretPos);
            hoodServo.setPosition(hoodPos);
        }
    }

}
