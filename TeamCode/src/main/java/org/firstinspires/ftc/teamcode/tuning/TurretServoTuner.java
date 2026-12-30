package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.GoalAngleFilter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.LongSupplier;

// finds every value marked "tuner" in Turret.java. there's no PID to tune: the servos hold their position by
// themselves, so what matters is that a servo position really means the angle we think it does
//
// 1. turn the turret by hand to about forward, the wires not twisted. press start: THE SERVOS TURN ON
// 2. dpad left/right (1 deg) and up/down (10 deg) until the shooter faces exactly forward. dpad left has to turn it
//    left, if it goes right press x
// 3. keep hands and wires clear and press a. THE TURRET TURNS ALMOST TO BOTH LIMITS, for about a minute
// b = servos off and end, any time
//
// what it does with the absolute encoder:
// - 20 deg steps to both limits and back, for servoRange (and the play in the gears)
// - each servo on its own at forward, for the difference between the two servo horns. if they don't match, the servos
//   push against each other. needs servos that let go without a signal (loss-of-signal setting in the axon programmer)
// - constant speed both ways, for lead (how far behind its target the turret is)
//
// the new values are live right away, copy the lines it shows into Turret.java to keep them. y runs it again
@TeleOp
public class TurretServoTuner extends OpMode {
    static final double STEP = 20;             // deg
    static final double EDGE = 8;              // deg to stay away from the limits
    static final double WAIT = 0.4, MEASURE = 0.15; // s after a step before reading the encoder, s to read it
    static final double NUDGE = 10;            // deg, every servo comparison comes from this far to the right
    static final double[] SPEEDS = {60, 120};  // deg/s
    static final double RAMP = 100;            // deg either side of forward

    static LongSupplier clock = System::nanoTime;

    private enum Part { FORWARD, STEPS, SERVOS, SPEED, DONE }

    private Turret turret;
    private Telemetry out;
    private Part part = Part.FORWARD;
    private String problem = null;

    private double position = 0;       // of servo 1. servo 2 is always at the same distance from its own forward
    private double forward1, forward2; // when a was pressed
    private double oldRange;
    private boolean oldEncoderReversed;
    private long since = 0;            // when this step started
    private double sum = 0;            // encoder deg from `reference` while measuring
    private int count = 0;
    private double reference = 0;      // encoder reading, so the average can't straddle 360 -> 0

    // positions away from forward: to the left limit, then the right one, then back to forward
    private final List<Double> stops = new ArrayList<>();
    private final List<Double> readings = new ArrayList<>(); // encoder deg, counted on past 360
    private int step = 0;

    private final double[] servoReading = new double[4];
    private int run = 0;
    private double lagSum = 0;
    private int lagCount = 0;
    private final double[] lagOfRun = new double[SPEEDS.length * 2];

    private boolean leadFound = false;
    private double play = 0, worst = 0, horns = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        begin(new Turret(hardwareMap), new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry));
        out.addLine("Turn the turret to about forward by hand. The servos turn on when you press start.");
        out.update();
    }

    void begin(Turret turret, Telemetry out) {
        this.turret = turret;
        this.out = out;
        position = Turret.servo1Forward;
    }

    @Override
    public void loop() {
        if (gamepad1.bWasPressed()) fail("stopped with b");
        double move = 0;
        if (gamepad1.dpadLeftWasPressed()) move += 1;
        if (gamepad1.dpadRightWasPressed()) move -= 1;
        if (gamepad1.dpadUpWasPressed()) move += 10;
        if (gamepad1.dpadDownWasPressed()) move -= 10;
        boolean flip = gamepad1.xWasPressed(), go = gamepad1.aWasPressed(), again = gamepad1.yWasPressed();

        if (part == Part.FORWARD) {
            if (flip) Turret.servosReversed = !Turret.servosReversed;
            moveForward(move);
            if (go) measure();
        } else if (part == Part.DONE && again) {
            problem = null;
            part = Part.FORWARD;
            position = Turret.servo1Forward;
        }
        update();
        showTelemetry();
    }

    void moveForward(double degrees) {
        position += Turret.degreesToPosition(degrees);
    }

    // the shooter faces forward now
    void measure() {
        double difference = Turret.servo2Forward - Turret.servo1Forward;
        forward1 = position;
        forward2 = position + difference;
        Turret.servo1Forward = forward1;
        Turret.servo2Forward = forward2;
        oldRange = Turret.servoRange;
        oldEncoderReversed = Turret.encoderReversed;

        stops.clear();
        readings.clear();
        double left = Turret.highestAngle() - EDGE, right = Turret.lowestAngle() + EDGE;
        if (left < 4 * STEP || right > -4 * STEP) {
            fail("the servos can't turn far enough both ways from here. put the servo horns on with the servos near the "
                    + "middle (position 0.5) while the shooter faces forward");
            return;
        }
        stops.add(0.0);
        for (double d = STEP; d <= left; d += STEP) stops.add(Turret.degreesToPosition(d));
        double last = (stops.size() - 1) * STEP;
        while (last - STEP >= right) stops.add(Turret.degreesToPosition(last -= STEP));
        while (last < 0) stops.add(Turret.degreesToPosition(last += STEP));
        step = 0;
        part = Part.STEPS;
        newStep();
    }

    private void newStep() {
        since = clock.getAsLong();
        sum = 0;
        count = 0;
    }

    private double seconds() {
        return (clock.getAsLong() - since) / 1e9;
    }

    // true once, with the average reading (away from `reference`) in sum
    private boolean measured() {
        if (seconds() < WAIT) return false;
        if (count == 0) reference = turret.getEncoderDegrees();
        sum += GoalAngleFilter.wrap(turret.getEncoderDegrees() - reference);
        count++;
        if (seconds() < WAIT + MEASURE || count < 3) return false;
        sum = sum / count;
        return true;
    }

    void update() {
        turret.periodic();
        switch (part) {
            case FORWARD:
                turret.setPositions(position, position + Turret.servo2Forward - Turret.servo1Forward);
                break;
            case STEPS:
                updateSteps();
                break;
            case SERVOS:
                updateServos();
                break;
            case SPEED:
                updateSpeed();
                break;
            default:
        }
    }

    private void updateSteps() {
        turret.setPositions(forward1 + stops.get(step), forward2 + stops.get(step));
        if (!measured()) return;

        double reading = reference + sum;
        if (step > 0) {
            double before = readings.get(step - 1);
            double moved = GoalAngleFilter.wrap(reading - before);
            reading = before + moved;
            // the first step says which way the encoder counts. after that every step has to look about right
            double expected = STEP * Turret.encoderPerTurret * (stops.get(step) > stops.get(step - 1) == !Turret.servosReversed ? 1 : -1);
            if (step == 1) Turret.encoderReversed = moved * expected < 0;
            double ratio = moved / expected * (Turret.encoderReversed ? -1 : 1);
            // a step after a turn-around is short by the play in the gears
            if (ratio < 0.3 || ratio > 1.3) {
                fail(String.format(Locale.US, "the encoder turned %.0f deg on a %.0f deg step. check that the turret moves "
                        + "freely, the encoder wire, and the servos' programmed range", moved, Math.abs(expected)));
                return;
            }
        }
        readings.add(reading);
        step++;
        if (step == stops.size()) fitSteps();
        else newStep();
    }

    // reading = a + slope * position, plus or minus half the play depending on which way it was turning
    private void fitSteps() {
        int n = stops.size() - 1; // the first stop was reached by hand, so its side of the play isn't known
        double[][] m = new double[3][4];
        for (int i = 1; i <= n; i++) {
            double way = Math.signum(stops.get(i) - stops.get(i - 1));
            double[] row = {1, stops.get(i), way / 2, readings.get(i)};
            for (int r = 0; r < 3; r++) for (int c = 0; c < 4; c++) m[r][c] += row[r] * row[c];
        }
        for (int p = 0; p < 3; p++) {
            for (int r = 0; r < 3; r++) {
                if (r == p) continue;
                double f = m[r][p] / m[p][p];
                for (int c = 0; c < 4; c++) m[r][c] -= f * m[p][c];
            }
        }
        double a = m[0][3] / m[0][0], slope = m[1][3] / m[1][1], gap = m[2][3] / m[2][2];
        worst = 0;
        for (int i = 1; i <= n; i++) {
            double way = Math.signum(stops.get(i) - stops.get(i - 1));
            worst = Math.max(worst, Math.abs(readings.get(i) - a - slope * stops.get(i) - gap * way / 2));
        }
        worst /= Turret.encoderPerTurret;
        play = Math.abs(gap) / Turret.encoderPerTurret;
        Turret.servoRange = Math.abs(slope) / Turret.encoderPerTurret / Turret.turretPerServo;
        Turret.encoderForward = ((a % 360) + 360) % 360;

        part = Part.SERVOS;
        step = 0;
        newStep();
    }

    // servo 1, servo 2, servo 1, servo 2, each coming from the same side so the play doesn't count
    private void updateServos() {
        double offset = step % 2 == 0 ? Turret.degreesToPosition(-NUDGE) : 0;
        boolean first = step / 2 % 2 == 0;
        turret.setPositions(first ? forward1 + offset : Double.NaN, first ? Double.NaN : forward2 + offset);
        if (!measured()) return;
        if (step % 2 == 1) servoReading[step / 2] = GoalAngleFilter.wrap(reference + sum - Turret.encoderForward);
        step++;
        newStep();
        if (step < 8) return;

        // turret deg, how much farther left servo 2 holds it than servo 1
        double way = Turret.encoderReversed ? -1 : 1;
        horns = way * (servoReading[1] + servoReading[3] - servoReading[0] - servoReading[2]) / 2 / Turret.encoderPerTurret;
        // both ends move half way, so the angle they hold together stays the same
        Turret.servo1Forward = forward1 + Turret.degreesToPosition(horns / 2);
        Turret.servo2Forward = forward2 - Turret.degreesToPosition(horns / 2);

        part = Part.SPEED;
        run = 0;
        newStep();
        lagSum = 0;
        lagCount = 0;
    }

    private void updateSpeed() {
        double speed = SPEEDS[run / 2];
        int way = run % 2 == 0 ? 1 : -1;
        double t = seconds() - 1; // the first second it goes to where the run starts
        double target = way * Math.min(RAMP, -RAMP + Math.max(0, t) * speed);
        double move = Turret.degreesToPosition(target);
        // the encoder was read just before, so compare it with the target from now
        if (t > 0.5 && target * way < RAMP - 5) {
            double expected = Turret.encoderForward + (Turret.encoderReversed ? -1 : 1) * target * Turret.encoderPerTurret;
            double off = GoalAngleFilter.wrap(expected - turret.getEncoderDegrees()) / Turret.encoderPerTurret;
            lagSum += (Turret.encoderReversed ? -1 : 1) * way * off;
            lagCount++;
        }
        turret.setPositions(Turret.servo1Forward + move, Turret.servo2Forward + move);
        if (t < 2 * RAMP / speed) return;

        lagOfRun[run] = lagSum / Math.max(1, lagCount);
        run++;
        newStep();
        lagSum = 0;
        lagCount = 0;
        if (run < lagOfRun.length) return;

        // deg behind = play / 2 + speed * lead, so the difference between the two speeds is only the lead
        double slow = (lagOfRun[0] + lagOfRun[1]) / 2, fast = (lagOfRun[2] + lagOfRun[3]) / 2;
        double lead = (fast - slow) / (SPEEDS[1] - SPEEDS[0]);
        leadFound = lead >= 0 && lead <= 0.4;
        Turret.lead = leadFound ? lead : 0;
        part = Part.DONE;
        turret.setTargetDegrees(0);
    }

    private void fail(String why) {
        if (part == Part.DONE) return;
        if (part == Part.STEPS) {
            Turret.servoRange = oldRange;
            Turret.encoderReversed = oldEncoderReversed;
        }
        problem = why;
        part = Part.DONE;
        turret.stop();
    }

    String getProblem() {
        return problem;
    }

    boolean isDone() {
        return part == Part.DONE;
    }

    private void showTelemetry() {
        switch (part) {
            case FORWARD:
                out.addLine("Make the shooter face exactly forward: dpad left/right 1 deg, up/down 10 deg");
                out.addLine("dpad left turns it right? press x");
                out.addLine("Then hands clear and press a. It turns almost to both limits");
                out.addData("Servo 1 position", "%.4f", position);
                break;
            case STEPS:
                out.addData("Measuring the range", "%d of %d", step + 1, stops.size());
                break;
            case SERVOS:
                out.addLine("Comparing the two servos");
                break;
            case SPEED:
                out.addData("Measuring how far it is behind", "%d of %d", run + 1, lagOfRun.length);
                break;
            default:
                if (problem != null) out.addLine("STOPPED: " + problem);
                else showResults();
                out.addLine("y = run it again");
        }
        if (part != Part.DONE) out.addLine("b = servos off");
        out.addData("Encoder", "%.1f deg   %.3f V", turret.getEncoderDegrees(), turret.getVoltage());
        out.update();
    }

    private void showResults() {
        out.addLine("DONE. Copy into Turret.java:");
        out.addLine(String.format(Locale.US, "servoRange = %.1f;", Turret.servoRange));
        out.addLine(String.format(Locale.US, "servo1Forward = %.4f;", Turret.servo1Forward));
        out.addLine(String.format(Locale.US, "servo2Forward = %.4f;", Turret.servo2Forward));
        out.addLine(String.format(Locale.US, "servosReversed = %b;", Turret.servosReversed));
        out.addLine(String.format(Locale.US, "lead = %.3f;", Turret.lead));
        out.addLine(String.format(Locale.US, "encoderForward = %.1f;", Turret.encoderForward));
        out.addLine(String.format(Locale.US, "encoderReversed = %b;", Turret.encoderReversed));
        out.addData("Play in the gears", "%.1f deg", play);
        out.addData("Worst angle error besides the play", "%.1f deg", worst);
        out.addData("Servos disagreed by", "%.1f deg (fixed)", horns);
        if (!leadFound) out.addLine("lead couldn't be measured, so it's 0. Run it again");
        if (play / 2 + worst > Turret.tolerance)
            out.addLine("That's more than Turret.tolerance, so it may never count as on target");
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
