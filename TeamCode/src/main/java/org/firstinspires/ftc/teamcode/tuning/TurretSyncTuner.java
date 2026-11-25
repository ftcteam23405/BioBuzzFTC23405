package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.Locale;

// syncs the two turret servos so they never fight: finds servo2Mirrored and servo2Offset.
// servo 2 always gets  servo2Mirrored ? 1 - servo1 + servo2Offset : servo1 + servo2Offset
//
// dpad left/right = servo2Offset -/+ fineStep   dpad down/up = -/+ coarseStep   left bumper = flip servo2Mirrored
// x = servo 1 to lowPos   a = to midPos   b = to highPos
// y = servo 1 power on/off   right bumper = servo 2 power on/off   (start = both on)
//
// 1. Set servo2Mirrored first: if the two servos face each other across the gear (the usual double servo
//    turret) it's true, if they face the same way it's false. if unsure, servo 2 off (rb), move servo 1 with
//    x / b and watch which way servo 2's horn gets dragged compared to servo 1's.
// 2. Press a (mid). Turn servo 2 OFF (rb) so only servo 1 holds the turret.
// 3. Turn servo 2 back ON (rb). If you hear / feel it buzz or the turret twitches, the servos disagree.
//    Nudge servo2Offset with the dpad until it's silent and the turret doesn't move when servo 2 turns on.
//    Easiest check: with servo 2 on, push the turret gently by hand each way, it should feel the same stiff
//    both ways, and the servos should go quiet when you let go.
// 4. Press x and b. It must stay quiet at both ends too. If it's quiet at mid but buzzes more and more toward
//    the ends, servo2Mirrored is wrong (or the servos have a different range / pwm settings).
// 5. Paste the two lines it prints into Turret.java. dashboard / panels changes are gone after a restart.
//
// the offset can only fix less than a tooth of the spline. if it needs more than ~0.03, pull servo 2's
// horn / gear and put it back one tooth over
@Configurable
@Config
@TeleOp
public class TurretSyncTuner extends OpMode {
    public static double fineStep = 0.001, coarseStep = 0.01;
    public static double lowPos = 0.2, midPos = 0.5, highPos = 0.8;

    private Turret turret;
    private JoinedTelemetry t;
    private double pos = midPos;
    private boolean on1 = true, on2 = true;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        t = new JoinedTelemetry(
                PanelsTelemetry.INSTANCE.getFtcTelemetry(),
                new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry())
        );
    }

    @Override
    public void init_loop() {
        t.addLine("start = both servos go to midPos " + midPos);
        t.update();
    }

    @Override
    public void start() {
        pos = midPos;
        turret.setServoPos(pos);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) Turret.servo2Offset += fineStep;
        if (gamepad1.dpadLeftWasPressed()) Turret.servo2Offset -= fineStep;
        if (gamepad1.dpadUpWasPressed()) Turret.servo2Offset += coarseStep;
        if (gamepad1.dpadDownWasPressed()) Turret.servo2Offset -= coarseStep;
        if (gamepad1.leftBumperWasPressed()) Turret.servo2Mirrored = !Turret.servo2Mirrored;

        if (gamepad1.xWasPressed()) pos = lowPos;
        if (gamepad1.aWasPressed()) pos = midPos;
        if (gamepad1.bWasPressed()) pos = highPos;
        if (gamepad1.yWasPressed()) on1 = !on1;
        if (gamepad1.rightBumperWasPressed()) on2 = !on2;

        turret.setPowered(on1, on2);
        turret.setServoPos(pos);
        turret.periodic();

        double p2 = Turret.servo2Pos(pos);
        t.addData("Servo 1", String.format(Locale.US, "%s  pos %.4f", on1 ? "ON " : "OFF", pos));
        t.addData("Servo 2", String.format(Locale.US, "%s  pos %.4f%s", on2 ? "ON " : "OFF", p2,
                p2 < 0 || p2 > 1 ? "  PAST 0..1, CLIPPED" : ""));
        t.addData("servo2Mirrored", Turret.servo2Mirrored);
        t.addData("servo2Offset", String.format(Locale.US, "%.4f%s", Turret.servo2Offset,
                Math.abs(Turret.servo2Offset) > 0.03 ? "  (big: move servo 2 a tooth instead)" : ""));
        t.addLine();
        t.addLine("paste into Turret.java:");
        t.addLine("public static boolean servo2Mirrored = " + Turret.servo2Mirrored + ";");
        t.addLine(String.format(Locale.US, "public static double servo2Offset = %.4f;", Turret.servo2Offset));
        t.update();
    }

    @Override
    public void stop() {
        turret.relax();
    }
}
