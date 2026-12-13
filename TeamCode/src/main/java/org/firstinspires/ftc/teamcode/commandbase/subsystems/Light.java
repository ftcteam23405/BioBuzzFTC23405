package org.firstinspires.ftc.teamcode.commandbase.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@Config
public class Light {

    private Servo intakeLight;

    public static double atShooterTargetColor = 0.722;
    public static double intakeFullColor = 0.35;
    public static double defaultColor = 0;

    public Light(HardwareMap hardwareMap) {
//        rpmLight = hardwareMap.get(Servo.class, "rpmLight");
        intakeLight = hardwareMap.get(Servo.class, "light");
    }

    private double lastPos = Double.NaN; // last position sent, NaN so the first one always goes through

    // Robot sets the light every loop, so only send it to the hub when it changes
    private void setPos(double pos) {
        if (pos == lastPos) return;
        lastPos = pos;
        intakeLight.setPosition(pos);
    }

    public void toFull() {
        setPos(intakeFullColor);
    }

//    public void toAtTargetColor() {
//        rpmLight.setPosition(atShooterTargetColor);
//    }

//    public void notAtRPM() {
//        rpmLight.setPosition(defaultColor);
//    }

    public void notFull() {
        setPos(defaultColor);
    }
}
