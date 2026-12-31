package org.firstinspires.ftc.teamcode.commandbase.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

// the latch on the shooter. TransferLatch is the older one on the transfer
@Configurable
@Config
public class ShooterLatch {
    private final Servo latchServo;
    // not measured yet. both are the same so the latch can't be driven into something. find them with ServoTester
    public static double closePos = 0.5;
    public static double openPos = 0.5;

    private boolean open = false;
    private double lastPos = Double.NaN; // last position sent, NaN so the first one always goes through

    public ShooterLatch(HardwareMap hardwareMap) {
        latchServo = hardwareMap.get(Servo.class, "shooterLatch");
    }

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

    // last commanded state, not measured
    public boolean isOpen() {
        return open;
    }
}
