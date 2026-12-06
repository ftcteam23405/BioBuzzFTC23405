package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;


// quick check of the double servo turret after TurretSyncTuner / TurretZeroTuner / TurretTuner.
// dpad up/down = target +/- bigStep   dpad left/right = target +/- smallStep (left = turret left)
// a = 0 (forward)   x = leftPreset   b = rightPreset   y = servos off (limp)
// ANGLE is a telemetry-only prediction (no servo feedback), it follows the command at Turret.servoSpeed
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
        turret = new Turret(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("point the shooter forward. start = turret goes to 0");
        telemetry.update();
    }

    @Override
    public void start() {
        turret.setPrediction(0);
        goTo(0);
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
        if (gamepad1.yWasPressed()) turret.relax();

        turret.periodic();

        telemetry.addData("Mode", turret.isEnabled() ? "HOLDING" : "OFF (turn by hand)");
        telemetry.addData("ANGLE (predicted, telemetry only)", "%.2f deg", turret.getPredictedAngle());
        telemetry.addData("Target", "%.2f deg", turret.getTarget());
        telemetry.addData("At target", turret.atTarget());
        telemetry.addData("Servo pos", "commanded %.4f   written 1: %.4f   2: %.4f",
                turret.getServoPos(), turret.getServo1Pos(), turret.getServo2Pos());
        telemetry.addLine();
        telemetry.addData("Range / wraps at", "pos %.4f to %.4f = %.1f to %.1f deg",
                Turret.lowPos(), Turret.highPos(), Turret.minAngle(), Turret.maxAngle());
        telemetry.addData("Forward", "pos %.4f  reversed %b", Turret.forwardPos, Turret.reversed);
        telemetry.addData("Servo 2", "mirrored %b  offset %.4f", Turret.servo2Mirrored, Turret.servo2Offset);
        telemetry.update();
    }

    private void goTo(double degrees) {
        target = Range.clip(degrees, Turret.minAngle(), Turret.maxAngle());
        turret.setTarget(target);
    }

    @Override
    public void stop() {
        turret.relax();
    }
}
