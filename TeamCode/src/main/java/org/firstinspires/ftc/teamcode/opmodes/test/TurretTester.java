package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;


// moves the turret to angles, to check the values from TurretServoTuner (run that one first)
// a = 0 (forward)   dpad up/down = target +/- bigStep   dpad left/right = target +/- smallStep (left = turret left)
// x = leftPreset   b = rightPreset   y = servos off
@Configurable
@Config
@TeleOp
public class TurretTester extends OpMode {
    public static double bigStep = 15;   // deg
    public static double smallStep = 1;  // deg
    public static double leftPreset = 90, rightPreset = -90;

    private Turret turret;
    private double target = 0; // deg

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        turret = new Turret(hardwareMap);
    }

    @Override
    public void init_loop() {
        update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) goTo(target + bigStep);
        if (gamepad1.dpadDownWasPressed()) goTo(target - bigStep);
        if (gamepad1.dpadLeftWasPressed()) goTo(target + smallStep);
        if (gamepad1.dpadRightWasPressed()) goTo(target - smallStep);

        if (gamepad1.aWasPressed()) goTo(0);
        if (gamepad1.xWasPressed()) goTo(leftPreset);
        if (gamepad1.bWasPressed()) goTo(rightPreset);
        if (gamepad1.yWasPressed()) turret.stop();

        update();
    }

    private void goTo(double degrees) {
        turret.setTargetDegrees(degrees);
        target = turret.getTargetDegrees(); // within the limits
    }

    private void update() {
        turret.periodic();

        if (turret.getWarning() != null) telemetry.addLine(turret.getWarning());
        telemetry.addData("Servos", turret.isEnabled() ? "ON" : "OFF");
        telemetry.addData("ANGLE", "%.2f deg", turret.getAngle());
        telemetry.addData("Target", "%.2f deg", target);
        telemetry.addData("ERROR", "%.2f deg", turret.isEnabled() ? turret.getError() : 0);
        telemetry.addData("At target", turret.atTarget());
        telemetry.addData("Encoder", "%.1f deg   %.3f V", turret.getEncoderDegrees(), turret.getVoltage());
        telemetry.addData("Limits", "%.0f to %.0f deg", Turret.lowestAngle(), Turret.highestAngle());
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }
}
