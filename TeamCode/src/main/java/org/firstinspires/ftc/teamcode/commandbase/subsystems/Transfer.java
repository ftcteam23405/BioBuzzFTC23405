package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
@Config
public class Transfer {
    // front = intake side, back = shooter side. the back only runs while shooting (or reversing), so while
    // intaking the front pushes balls up to it and they stop there
    private final DcMotorEx frontMotor, backMotor;
    public static double transferOnSpeed = 1;
    public static double transferOffSpeed = 0;
    public static double transferReverseSpeed = -1;

    private final DigitalChannel frontLaser, backLaser;

    public Transfer(HardwareMap hardwareMap) {
        frontMotor = hardwareMap.get(DcMotorEx.class, "transferFront");
        frontMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        frontMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        backMotor = hardwareMap.get(DcMotorEx.class, "transferBack");
        backMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        backMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        frontLaser = hardwareMap.get(DigitalChannel.class, "laserFront");
        frontLaser.setMode(DigitalChannel.Mode.INPUT);

        backLaser = hardwareMap.get(DigitalChannel.class, "laserBack");
        backLaser.setMode(DigitalChannel.Mode.INPUT);
    }

    // last powers sent, NaN so the first ones always go through
    private double lastFrontPower = Double.NaN, lastBackPower = Double.NaN;

    // called every loop, so only send a power to the hub when it changes (each write is a hub command)
    private void setPower(double front, double back) {
        if (front != lastFrontPower) {
            lastFrontPower = front;
            frontMotor.setPower(front);
        }
        if (back != lastBackPower) {
            lastBackPower = back;
            backMotor.setPower(back);
        }
    }

    // last power sent, NaN if nothing has been sent yet
    public double getFrontPower() {
        return lastFrontPower;
    }

    public double getBackPower() {
        return lastBackPower;
    }

    public void transferOff() {
        setPower(transferOffSpeed, transferOffSpeed);
    }

    // shooting: both motors
    public void transferOn() {
        setPower(transferOnSpeed, transferOnSpeed);
    }

    // intaking: front only
    public void transferIntake() {
        setPower(transferOnSpeed, transferOffSpeed);
    }

    public void transferReverse() {
        setPower(transferReverseSpeed, transferReverseSpeed);
    }

    public boolean ballAtFront() {
        return frontLaser.getState();
    }

    public boolean ballAtBack() {
        return backLaser.getState();
    }

    // a ball at both ends
    public boolean isFull() {
        return ballAtFront() && ballAtBack();
    }

    public CommandBuilder off() {
        return Commands.instant(this::transferOff);
    }

    public CommandBuilder on() {
        return Commands.instant(this::transferOn);
    }

    public CommandBuilder reverse() {
        return Commands.instant(this::transferReverse);
    }

    public String getCurrent() {
        return "Transfer Front Motor: " + frontMotor.getCurrent(CurrentUnit.AMPS)
                + ", Back Motor: " + backMotor.getCurrent(CurrentUnit.AMPS);
    }
}
