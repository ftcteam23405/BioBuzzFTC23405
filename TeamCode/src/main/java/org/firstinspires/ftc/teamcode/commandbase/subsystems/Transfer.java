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
    private final DcMotorEx transferMotor;
    public static double transferOnSpeed = 1;
    public static double transferOffSpeed = 0;
    public static double transferReverseSpeed = -1;

    private final DigitalChannel laser;

    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        laser = hardwareMap.get(DigitalChannel.class, "laser");
        laser.setMode(DigitalChannel.Mode.INPUT);
    }

    private double lastPower = Double.NaN; // last power sent, NaN so the first one always goes through

    // called every loop, so only send it to the hub when it changes (each write is a hub command)
    public void setPower(double power){
        if (power == lastPower) return;
        lastPower = power;
        transferMotor.setPower(power);
    }

    // last power sent, NaN if nothing has been sent yet
    public double getPower() {
        return lastPower;
    }

    public void transferOff() {
        setPower(transferOffSpeed);
    }

    public void transferOn() {
        setPower(transferOnSpeed);
    }

    public void transferReverse() {
        setPower(transferReverseSpeed);
    }

    public boolean isFull() {
        return laser.getState();
    }

    public CommandBuilder off() {
        return Commands.instant(() -> setPower(transferOffSpeed));
    }

    public CommandBuilder on() {
        return Commands.instant(() -> setPower(transferOnSpeed));
    }

    public CommandBuilder reverse() {
        return Commands.instant(() -> setPower(transferReverseSpeed));
    }

    public String getCurrent() {
        return "Transfer Motor: " + transferMotor.getCurrent(CurrentUnit.AMPS);
    }
}
