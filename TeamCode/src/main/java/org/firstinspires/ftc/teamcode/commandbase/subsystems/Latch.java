package org.firstinspires.ftc.teamcode.commandbase.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@Config
public class Latch {
    private Servo latchServo;
    public static double closePos = 0.43;
    public static double intakePos = 0.3; //do not use
    public static double openPos = 0.6;

    public Latch(HardwareMap hardwareMap){
        latchServo = hardwareMap.get(Servo.class, "latch");
    }

    private boolean open = false;

    public void close() {
        latchServo.setPosition(closePos);
        open = false;
    }

    public void open() {
        latchServo.setPosition(openPos);
        open = true;
    }

    public void intake() {
        latchServo.setPosition(intakePos);
        open = false;
    }

    public CommandBuilder toIntakePos() {
        return Commands.instant(this::intake);
    }
    public CommandBuilder toOpenPos() { return Commands.instant(this::open); }
    public CommandBuilder toClosePos() { return Commands.instant(this::close); }

    // last commanded state. comparing getPosition() to openPos with == breaks when openPos is tuned live
    public boolean isOpen() {
        return open;
    }
}
