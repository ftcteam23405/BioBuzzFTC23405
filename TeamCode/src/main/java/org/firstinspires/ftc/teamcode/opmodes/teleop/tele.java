package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Light;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;


@TeleOp
public class tele extends OpMode {
    Robot robot;
    DcMotorEx shooterMotor;
    DcMotorEx turretMotor;
    DcMotorEx intakeMotor;
    Servo latchServo,hoodServo;
    Servo leftFlowerMech,rightFlowerMech;
    Light light;
    static double latchpos = 0.5;
    static double flowerpos = 0.5;
    static double hoodpos = 0.5;
    @Override
    public void init() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        latchServo = hardwareMap.get(Servo.class, "latch");
        leftFlowerMech = hardwareMap.get(Servo.class, "leftFlowerServo");
        rightFlowerMech = hardwareMap.get(Servo.class, "rightFlowerServo");
        hoodServo = hardwareMap.get(Servo.class,"llServo");
        robot = new Robot(hardwareMap, Alliance.BLUE);
        light = new Light(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.right_bumper) {
            turretMotor.setPower(0.25);
        }
        else if (gamepad1.left_bumper) {
            turretMotor.setPower(-0.25);
        }
        else {
            turretMotor.setPower(0);
        }

        if (gamepad1.left_trigger_pressed) {
            intakeMotor.setPower(1);
            light.toFull();
        }
        else if (gamepad1.right_trigger_pressed) {
            intakeMotor.setPower(-1);
            light.notFull();
        }
        else {
            intakeMotor.setPower(0);
        }
        if (gamepad1.aWasPressed()) {
            flowerpos += 0.01;
        }
        else if (gamepad1.bWasPressed()) {
            flowerpos -= 0.01;
        }
        if (gamepad1.xWasPressed()) {
            latchpos += 0.01;
        }
        else if (gamepad1.yWasPressed()) {
            latchpos -= 0.01;
        }
        if(gamepad1.startWasPressed()) {
            hoodpos += 0.01;
        }
        else if (gamepad1.backWasPressed()) {
            hoodpos -= 0.01;
        }
        latchServo.setPosition(latchpos);
        leftFlowerMech.setPosition(flowerpos);
        rightFlowerMech.setPosition(1-flowerpos);
        hoodServo.setPosition(hoodpos);


        //latch close 0.6 open 0.4
        //flower mech down 0.25 0.66
        telemetry.addData("latch pos", latchpos);
        telemetry.addData("flower pos", flowerpos);
        telemetry.addData("hood pos", hoodpos);

        telemetry.update();
    }
}
