package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.Locale;

// main turret tuner for the double servo turret. run TurretSyncTuner and TurretZeroTuner FIRST.
// three modes, back = next mode. in every mode: left bumper = servos off (limp)   right bumper = servos on
//
// WRAP mode (pick where the turret wraps):
//   dpad up/down = servo 1 pos +/- bigPosStep   dpad left/right = +/- smallPosStep
//   a = SET wrapPos HERE   x = go to the current wrapPos   b = go to forwardPos
//   move the turret to the servo pos where you want it to wrap (usually where the wires run out, or right
//   behind the robot) and press a. telemetry shows the turn of angles tracking will use. paste wrapPos into
//   Turret.java, dashboard / panels changes are gone after a restart
//
// ANGLE mode (check the angle math):
//   dpad up/down = target +/- bigStep deg   dpad left/right = +/- smallStep deg (left = turret left)
//   a = 0 (forward)   x = +90 (should point straight LEFT)   b = -90 (straight RIGHT)   y = start/stop stepping
//   if +90 / -90 don't land square, servoRange or gearRatio is off: degrees really turned / 90 = how far off.
//   stepping goes between stepA and stepB every holdTime, to watch it move. Estimate is telemetry only: if you
//   want it to look right, raise Turret.servoSpeed if it lags behind the real turret, lower it if it's ahead
//
// WRAP TEST mode (watch it wrap):
//   right stick x = spin a fake goal angle at up to sweepSpeed deg/s   a = goal back to 0   x = reset wraps
//   the turret follows the goal like tracking does. as the goal passes the wrap the turret should wait until
//   it's wrapBuffer past, then swing a full turn ONCE (Wraps +1). if it flips back and forth raise wrapBuffer
@Configurable
@Config
@TeleOp
public class TurretTuner extends OpMode {
    public static double bigPosStep = 0.05, smallPosStep = 0.005;
    public static double bigStep = 15, smallStep = 1; // deg
    public static double stepA = 45, stepB = -45;     // deg
    public static double holdTime = 1.5;              // s
    public static double sweepSpeed = 120;            // deg/s at full stick

    private enum Mode { WRAP, ANGLE, WRAP_TEST }

    private Turret turret;
    private JoinedTelemetry t;
    private Mode mode = Mode.WRAP;

    private double pos;          // WRAP mode servo 1 pos
    private double angleTarget;  // ANGLE mode deg
    private boolean stepping = false, atA = true;
    private final ElapsedTime stepTimer = new ElapsedTime();

    private double goal = 0;     // WRAP TEST deg, unwrapped (keeps counting past 360)
    private double lastTarget = Double.NaN;
    private int wraps = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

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
        t.addLine("point the shooter forward, then press start. the turret goes to forwardPos on start");
        t.addData("forwardPos", Turret.forwardPos);
        t.addData("wrapPos", Turret.wrapPos);
        t.update();
    }

    @Override
    public void start() {
        turret.setPrediction(0);
        enterMode(Mode.WRAP);
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();

        if (gamepad1.backWasPressed()) enterMode(Mode.values()[(mode.ordinal() + 1) % Mode.values().length]);
        if (gamepad1.leftBumperWasPressed()) {
            stepping = false;
            turret.relax();
        }
        if (gamepad1.rightBumperWasPressed()) enterMode(mode);

        switch (mode) {
            case WRAP:
                wrapMode();
                break;
            case ANGLE:
                angleMode();
                break;
            default:
                wrapTestMode(dt);
        }

        turret.periodic();
        telemetryCommon();
        t.update();
    }

    private void enterMode(Mode m) {
        mode = m;
        stepping = false;
        switch (m) {
            case WRAP:
                pos = turret.isEnabled() ? Turret.angleToPos(turret.getCommand()) : Turret.forwardPos;
                turret.setServoPos(pos);
                break;
            case ANGLE:
                angleTarget = turret.isEnabled() ? Range.clip(turret.getCommand(), Turret.minAngle(), Turret.maxAngle()) : 0;
                turret.setTarget(angleTarget);
                break;
            default:
                goal = 0;
                wraps = 0;
                lastTarget = Double.NaN;
                turret.setTarget(Turret.unwrap(goal, 0));
        }
    }

    private void wrapMode() {
        if (gamepad1.dpadUpWasPressed()) jog(bigPosStep);
        if (gamepad1.dpadDownWasPressed()) jog(-bigPosStep);
        if (gamepad1.dpadRightWasPressed()) jog(smallPosStep);
        if (gamepad1.dpadLeftWasPressed()) jog(-smallPosStep);
        if (gamepad1.aWasPressed()) Turret.wrapPos = pos;
        if (gamepad1.xWasPressed()) jogTo(Turret.wrapPos);
        if (gamepad1.bWasPressed()) jogTo(Turret.forwardPos);

        t.addLine("--- WRAP (back = next mode) ---");
        t.addData("Servo 1 pos", String.format(Locale.US, "%.4f  (%.1f deg)", pos, Turret.posToAngle(pos)));
        t.addLine("a = set wrapPos here   x = go to wrapPos   b = go to forward");
        t.addLine();
        t.addLine("paste into Turret.java:");
        t.addLine(String.format(Locale.US, "public static double wrapPos = %.4f;", Turret.wrapPos));
    }

    private void jog(double step) {
        jogTo(pos + step);
    }

    private void jogTo(double p) {
        pos = Range.clip(p, Turret.lowPos(), Turret.highPos());
        turret.setServoPos(pos);
    }

    private void angleMode() {
        if (gamepad1.dpadUpWasPressed()) goTo(angleTarget + bigStep);
        if (gamepad1.dpadDownWasPressed()) goTo(angleTarget - bigStep);
        if (gamepad1.dpadLeftWasPressed()) goTo(angleTarget + smallStep);
        if (gamepad1.dpadRightWasPressed()) goTo(angleTarget - smallStep);
        if (gamepad1.aWasPressed()) goTo(0);
        if (gamepad1.xWasPressed()) goTo(90);
        if (gamepad1.bWasPressed()) goTo(-90);
        if (gamepad1.yWasPressed()) {
            stepping = !stepping;
            if (stepping) step(true);
        }

        if (stepping && stepTimer.seconds() > holdTime) step(!atA);

        t.addLine("--- ANGLE (back = next mode) ---");
        t.addData("Target", String.format(Locale.US, "%.1f deg", turret.getTarget()));
        t.addData("Predicted angle (telemetry only)", String.format(Locale.US, "%.1f deg", turret.getPredictedAngle()));
        t.addData("Stepping", stepping ? String.format(Locale.US, "%.0f <-> %.0f deg", stepA, stepB) : "off (y)");
        t.addData("servoSpeed (prediction only)", String.format(Locale.US, "%.0f deg/s", Turret.servoSpeed));
    }

    private void goTo(double degrees) {
        stepping = false;
        angleTarget = Range.clip(degrees, Turret.minAngle(), Turret.maxAngle());
        turret.setTarget(angleTarget);
    }

    private void step(boolean toA) {
        atA = toA;
        angleTarget = toA ? stepA : stepB;
        turret.setTarget(angleTarget);
        stepTimer.reset();
    }

    private void wrapTestMode(double dt) {
        if (gamepad1.aWasPressed()) goal = 0;
        if (gamepad1.xWasPressed()) wraps = 0;
        goal += gamepad1.right_stick_x * sweepSpeed * dt;

        double target = Turret.unwrap(goal, turret.getTarget());
        if (!Double.isNaN(lastTarget) && Math.abs(target - lastTarget) > 180) wraps++;
        lastTarget = target;
        turret.setTarget(target);

        double heading = goal - 360 * Math.floor((goal + 180) / 360); // -180..180
        t.addLine("--- WRAP TEST (back = next mode) ---");
        t.addData("Goal", String.format(Locale.US, "%.1f deg", heading));
        t.addData("Target", String.format(Locale.US, "%.1f deg", turret.getTarget()));
        t.addData("Predicted angle (telemetry only)", String.format(Locale.US, "%.1f deg", turret.getPredictedAngle()));
        t.addData("Wraps", wraps);
        t.addData("Clamped (goal in dead zone)", Math.abs(heading - wrap180(target)) > 0.5);
    }

    private static double wrap180(double deg) {
        return deg - 360 * Math.floor((deg + 180) / 360);
    }

    private void telemetryCommon() {
        t.addLine();
        t.addData("Servos", turret.isEnabled() ? "ON" : "OFF (lb = off, rb = on)");
        t.addData("Servo pos", String.format(Locale.US, "1: %.4f   2: %.4f", turret.getServo1Pos(), turret.getServo2Pos()));
        t.addData("Servo range", String.format(Locale.US, "%.4f to %.4f  =  %.1f to %.1f deg",
                Turret.lowPos(), Turret.highPos(), Turret.minAngle(), Turret.maxAngle()));
        t.addData("Wrap", String.format(Locale.US, "pos %.4f  =  %.1f deg", Turret.wrapPos, Turret.wrapAngle()));
        t.addData("Tracking range", String.format(Locale.US, "%.1f to %.1f deg  (+/- %.1f buffer)",
                Math.max(Turret.minAngle(), Turret.windowLow()), Math.min(Turret.maxAngle(), Turret.windowHigh()), Turret.wrapBuffer));
        double dead = 360 - (Math.min(Turret.maxAngle(), Turret.windowHigh()) - Math.max(Turret.minAngle(), Turret.windowLow()));
        t.addData("Dead zone", dead > 0.5 ? String.format(Locale.US, "%.1f deg it can't reach", dead) : "none, full turn");
        t.addData("Scale", String.format(Locale.US, "%.1f deg per 1.0 pos (servoRange %.0f / gearRatio %.2f)",
                Turret.degreesPerPos(), Turret.servoRange, Turret.gearRatio));
    }

    @Override
    public void stop() {
        turret.relax();
    }
}
