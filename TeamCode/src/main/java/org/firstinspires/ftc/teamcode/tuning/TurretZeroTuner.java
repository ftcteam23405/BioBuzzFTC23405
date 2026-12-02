package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.Locale;

// finds forwardPos: the servo 1 pos where the shooter faces straight forward, and checks the turn direction.
// run TurretSyncTuner first so both servos agree.
//
// dpad up/down = servo 1 pos +/- bigStep   dpad left/right = +/- smallStep (left/right = turret left/right once
// reversed is right)   a = SAVE forwardPos HERE   b = go to forwardPos   x = go to +checkAngle   y = flip reversed
// left bumper = servos off   right bumper = servos on
//
// 1. press start, the turret goes to the current forwardPos.
// 2. jog with the dpad until the shooter points dead straight forward (line it up with the drivetrain), press a.
// 3. press x. the turret should turn LEFT (counterclockwise from above) by checkAngle. if it went right, press y
//    (flips reversed) and x again.
// 4. paste the two lines it prints into Turret.java. dashboard / panels changes are gone after a restart
//
// if the shooter can't get to forward because the servo is at 0 or 1, the servo horn / gear is a tooth or more
// off on the shaft: pull it, put the servos at 0.5 (b with forwardPos = 0.5), re-mesh with the shooter forward
@Configurable
@Config
@TeleOp
public class TurretZeroTuner extends OpMode {
    public static double bigStep = 0.02, smallStep = 0.001;
    public static double checkAngle = 45; // deg

    private Turret turret;
    private JoinedTelemetry t;
    private double pos;
    private String status = "";

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        pos = Turret.forwardPos;
        t = new JoinedTelemetry(
                PanelsTelemetry.INSTANCE.getFtcTelemetry(),
                new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry())
        );
    }

    @Override
    public void init_loop() {
        t.addLine("start = turret goes to forwardPos " + Turret.forwardPos);
        t.update();
    }

    @Override
    public void start() {
        jogTo(Turret.forwardPos);
    }

    @Override
    public void loop() {
        // dpad left = turret left, so the pos direction follows reversed
        double left = Turret.reversed ? -1 : 1;
        if (gamepad1.dpadUpWasPressed()) jogTo(pos + bigStep);
        if (gamepad1.dpadDownWasPressed()) jogTo(pos - bigStep);
        if (gamepad1.dpadLeftWasPressed()) jogTo(pos + left * smallStep);
        if (gamepad1.dpadRightWasPressed()) jogTo(pos - left * smallStep);

        if (gamepad1.aWasPressed()) {
            Turret.forwardPos = pos;
            turret.setPrediction(0);
            status = "saved forwardPos = " + fmt(pos);
        }
        if (gamepad1.bWasPressed()) jogTo(Turret.forwardPos);
        if (gamepad1.xWasPressed()) {
            pos = Range.clip(Turret.angleToPos(checkAngle), 0, 1);
            turret.setServoPos(pos);
            status = "went to +" + checkAngle + " deg: did it turn LEFT? if not press y";
        }
        if (gamepad1.yWasPressed()) {
            Turret.reversed = !Turret.reversed;
            status = "reversed = " + Turret.reversed + ", press x to check again";
        }
        if (gamepad1.leftBumperWasPressed()) turret.relax();
        if (gamepad1.rightBumperWasPressed()) turret.setServoPos(pos);

        turret.periodic();

        t.addData("Servos", turret.isEnabled() ? "ON" : "OFF");
        t.addData("Servo 1 pos", fmt(pos));
        t.addData("Servo 2 pos", fmt(turret.getServo2Pos()));
        t.addData("Angle at this pos", String.format(Locale.US, "%.1f deg (with the current forwardPos)", Turret.posToAngle(pos)));
        t.addData("forwardPos", fmt(Turret.forwardPos));
        t.addData("reversed", Turret.reversed);
        t.addLine(status);
        t.addLine();
        t.addLine("paste into Turret.java:");
        t.addLine("public static double forwardPos = " + fmt(Turret.forwardPos) + ";");
        t.addLine("public static boolean reversed = " + Turret.reversed + ";");
        t.update();
    }

    private void jogTo(double p) {
        pos = Range.clip(p, Turret.lowPos(), Turret.highPos());
        turret.setServoPos(pos);
    }

    private static String fmt(double v) {
        return String.format(Locale.US, "%.4f", v);
    }

    @Override
    public void stop() {
        turret.relax();
    }
}
