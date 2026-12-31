package org.firstinspires.ftc.teamcode.commandbase.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@Config
public class TransferLatch {
    private Servo latchServo;
    public static double closePos = 0.43;
    public static double intakePos = 0.3; //do not use
    public static double openPos = 0.7;

    public TransferLatch(HardwareMap hardwareMap){
        latchServo = hardwareMap.get(Servo.class, "latch");
    }

    private boolean open = false;
    private double lastPos = Double.NaN; // last position sent, NaN so the first one always goes through

    // teleop closes the latch every loop, so only send it to the hub when it changes
    private void setPos(double pos) {
        if (pos == lastPos) return;
        lastPos = pos;
        latchServo.setPosition(pos);
    }

    public void close() {
        setPos(closePos);
        open = false;
    }

    public void open() {
        setPos(openPos);
        open = true;
    }

    public void intake() {
        setPos(intakePos);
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
