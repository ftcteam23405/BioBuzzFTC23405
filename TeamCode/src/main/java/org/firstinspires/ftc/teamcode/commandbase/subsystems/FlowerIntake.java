package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@Configurable
public class FlowerIntake {

    public final Servo rightFlowerServo; // leftFlowerServo;

    public static double upPos = 0.5;

    public static double middlePos = 0.5;
    public static double downPos = 0;

    public FlowerIntake(HardwareMap hardwareMap) {
        rightFlowerServo = hardwareMap.get(Servo.class, "rightFlower");
       // leftFlowerServo = hardwareMap.get(Servo.class, "leftFlower");
    }

    private double lastPos = Double.NaN;

    public void setPos(double pos) {
        lastPos = pos;
        rightFlowerServo.setPosition(pos);
        // leftFlowerServo.setPosition(pos);
    }

    // last position sent, NaN if it hasn't been set yet
    public double getPos() {
        return lastPos;
    }

    public void toUp() {
        setPos(upPos);
    }

    public void toDown() {
        setPos(downPos);
    }

    public CommandBuilder up() {
        return Commands.instant(() -> setPos(upPos));
    }

    public CommandBuilder down() {
        return Commands.instant(() -> setPos(downPos));
    }

    public boolean isDown() {
        return ((rightFlowerServo.getPosition() - downPos) == 0);
    }
}
