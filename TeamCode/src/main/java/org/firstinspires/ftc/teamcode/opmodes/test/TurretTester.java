package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;


// a = go to 0 (forward)   dpad up/down = target +/- bigStep   dpad left/right = target +/- smallStep (left = turret left)
// x = leftPreset   b = rightPreset   y = servos off
//
// FIRST, with the servos off, turn the turret left by hand and watch FEEDBACK and ENCODER (0-360 deg). they should go
// up. if one goes down, set Turret.feedbackReversed / encoderReversed to true. if MISMATCH changes as you turn (once
// forward is set), one of those two or a voltage range is wrong
//
// SETTING FORWARD (once, and again only if a gear, a servo horn or the encoder comes off or slips). hands off the
// turret, servos can jump at the first press:
// 1. turn the turret by hand to about forward, with FEEDBACK near 180
// 2. left bumper = only servo 1 on. dpad up/down/left/right moves it until the shooter faces exactly forward.
//    if dpad left turns the turret right, set Turret.servo1Reversed to true
// 3. back = save
// 4. right bumper = only servo 2 on. do the same, then back. this keeps the two servos from fighting each other
// 5. copy the SAVED lines into Turret.java. until then they're gone when the robot restarts
//
// THEN press a, and go to 90 and 180 deg both ways. if ERROR grows with the angle, change Turret.servoRange
//
// the servos have to let go without a signal ("Loss-of-Signal behavior" in the axon programmer), or y can't free them
//
// WRAP TEST: press y, turn the turret by hand past the servos' range. the warning should show up and a, x, b do nothing.
// turn it back to forward and let go: 1 s later the turret goes to its target and ANGLE is right again
@Configurable
@Config
@TeleOp
public class TurretTester extends OpMode {
    public static double bigStep = 15;   // deg
    public static double smallStep = 1;  // deg
    public static double leftPreset = 90, rightPreset = -90;

    private Turret turret;
    private double target = 0; // deg
    private double minFeedbackSeen = Double.NaN, maxFeedbackSeen = Double.NaN;
    private double minVoltSeen = Double.NaN, maxVoltSeen = Double.NaN;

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
    public void start() {
        target = turret.getAngle();
    }

    @Override
    public void loop() {
        double step = 0;
        if (gamepad1.dpadUpWasPressed()) step += bigStep;
        if (gamepad1.dpadDownWasPressed()) step -= bigStep;
        if (gamepad1.dpadLeftWasPressed()) step += smallStep;
        if (gamepad1.dpadRightWasPressed()) step -= smallStep;

        if (gamepad1.leftBumperWasPressed()) turret.moveOneServo(1, turret.estimateServo1Position());
        if (gamepad1.rightBumperWasPressed()) turret.moveOneServo(2, Turret.servo2Forward);

        boolean save = gamepad1.backWasPressed();
        int servo = turret.getMovingServo();
        if (servo != 0) {
            if (step != 0) {
                boolean reversed = servo == 1 ? Turret.servo1Reversed : Turret.servo2Reversed;
                double change = step / Turret.turretPerServo / Turret.servoRange;
                turret.moveOneServo(servo, turret.getMovingServoPosition() + (reversed ? -change : change));
            }
            if (save) turret.saveForward();
        } else if (step != 0) {
            goTo(target + step);
        }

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

        double f = turret.getFeedbackVoltage(), v = turret.getVoltage();
        if (Double.isNaN(minFeedbackSeen) || f < minFeedbackSeen) minFeedbackSeen = f;
        if (Double.isNaN(maxFeedbackSeen) || f > maxFeedbackSeen) maxFeedbackSeen = f;
        if (Double.isNaN(minVoltSeen) || v < minVoltSeen) minVoltSeen = v;
        if (Double.isNaN(maxVoltSeen) || v > maxVoltSeen) maxVoltSeen = v;

        if (turret.getWarning() != null) telemetry.addLine(turret.getWarning());
        int servo = turret.getMovingServo();
        telemetry.addData("Mode", servo != 0 ? "MOVING ONLY SERVO " + servo + " (back = this is forward)"
                : turret.isEnabled() ? "ON" : "OFF (turn by hand)");
        telemetry.addData("Wrap check", turret.getCheckState());
        telemetry.addLine();
        telemetry.addData("ANGLE", "%.2f deg", turret.getAngle());
        telemetry.addData("Target", "%.2f deg", turret.isEnabled() ? turret.getTargetDegrees() : target);
        telemetry.addData("ERROR", "%.2f deg", turret.isEnabled() ? turret.getError() : 0);
        telemetry.addData("At target", turret.atTarget());
        telemetry.addLine();
        telemetry.addData("FEEDBACK", "%.1f deg   %.3f V  (seen %.3f to %.3f, set %.2f to %.2f)", turret.getFeedbackDegrees(),
                f, minFeedbackSeen, maxFeedbackSeen, Turret.minFeedbackVoltage, Turret.maxFeedbackVoltage);
        telemetry.addData("ENCODER", "%.1f deg   %.3f V  (seen %.3f to %.3f, set %.2f to %.2f)", turret.getEncoderDegrees(),
                v, minVoltSeen, maxVoltSeen, Turret.minVoltage, Turret.maxVoltage);
        telemetry.addData("MISMATCH", "%.1f encoder deg  (should stay near 0 everywhere)", turret.getMismatch());
        telemetry.addLine();
        telemetry.addLine("SAVED, for Turret.java:");
        telemetry.addLine(String.format("servo1Forward = %.4f   servo2Forward = %.4f", Turret.servo1Forward, Turret.servo2Forward));
        telemetry.addLine(String.format("feedbackForward = %.1f   encoderForward = %.1f", Turret.feedbackForward, Turret.encoderForward));
        telemetry.addData("Limits", "%.0f to %.0f deg", Turret.lowestAngle(), Turret.highestAngle());
        telemetry.update();
    }

    @Override
    public void stop() {
        turret.stop();
    }
}
