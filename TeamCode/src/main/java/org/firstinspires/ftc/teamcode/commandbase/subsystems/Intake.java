package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
@Config
public class Intake {
    private final DcMotorEx intakeMotor;
    public static double intakeOffSpeed = 0;
    public static double intakeOnSpeed = 1;
    public static double intakeReverseSpeed = -1;


    public Intake(HardwareMap hardwareMap){
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

    }

    private double lastPower = Double.NaN; // last power sent, NaN so the first one always goes through

    // called every loop, so only send it to the hub when it changes (each write is a hub command)
    public void setPower(double power){
        if (power == lastPower) return;
        lastPower = power;
        intakeMotor.setPower(power);
    }

    // last power sent, NaN if nothing has been sent yet
    public double getPower() {
        return lastPower;
    }

    public void intakeOff() {
        setPower(intakeOffSpeed);
    }

    public void intakeOn() {
        setPower(intakeOnSpeed);
    }

    public void intakeReverse() {
        setPower(intakeReverseSpeed);
    }


    public CommandBuilder off() {
        return Commands.instant(() -> setPower(intakeOffSpeed));
    }

    public CommandBuilder on() {
        return Commands.instant(() -> setPower(intakeOnSpeed));
    }

    public CommandBuilder reverse() {
        return Commands.instant(() -> setPower(intakeReverseSpeed));
    }

    public String getCurrent() {
        return "Intake Motor: " + intakeMotor.getCurrent(CurrentUnit.AMPS);
    }
}
