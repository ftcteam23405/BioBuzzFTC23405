package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.LiveView;
import org.firstinspires.ftc.teamcode.commandbase.util.RobotLogger;

import java.io.File;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.LongSupplier;

// tunes the turret's kP, kD and kS by itself, starting from the gains that are live.
// THE TURRET STARTS MOVING AS SOON AS YOU PRESS START, up to ~135 deg to each side.
// put the shooter within 45 deg of forward first (it slowly goes to forward by itself from there), keep hands and wires clear, and stay next to stop. it takes 3-5 minutes.
// b = motor off and end
//
// 1. all around in 28 deg moves, at each stop: slowly adds power until the turret starts to move, then a 6 deg move
//    onto a target. shows where friction is high and where the gains stop short
// 2. 45 deg steps at 0.4 power. changes one gain at a time by a little and keeps what settles faster
// 3. sets kS from the most power it needed in 1, then 4 deg steps where friction is low. lowers kS if they buzz
// 4. 45 deg steps at 0.6 and 0.8 power, then 120 deg and 270 deg steps at 0.4, 0.6, 0.8 and 1. it only goes up if
//    the one before was stable
// 5. tries changes again on all the sizes together, then compares the old and the new gains
// 6. the 6 deg moves all around again with the new gains
//
// the motor is turned off and the old gains come back if: it goes 120 ticks from forward or the wrong way, the swings
// grow, it pushes without moving, the battery is under 11 V, the two encoders disagree, a loop takes too long,
// there's an error, or it takes 5 minutes
//
// watch it: graph Target and Position in panels, or in AdvantageScope (see LiveView, this turns it on by itself).
// everything is under Turret Tuning in the log too. the table of results is in /sdcard/FIRST/turrettuning
//
// the new gains stay live until the app restarts, copy them into Turret.java to keep them
@TeleOp
public class TurretStepTuner extends OpMode {
    static final double MAX_KP = 0.03, MAX_KD = 0.003, MAX_KS = 0.2;
    static final double LEAST_KD = 0.00075; // below this, buzzing lowers kS before kD
    static final double[] POWERS = {0.4, 0.6, 0.8, 1}; // the last one is only for moves over Turret.wrapError
    static final int MOST_NEAR = 2; // of POWERS, for the shorter moves

    // ticks either side of forward: 4, 45, 120 and 270 deg steps. all halfway between two encoder counts, so the
    // counts on both sides are inside the tolerance and the sizes can be compared
    static final double SMALL = 1.5, NORMAL = 16.5, FAR = 44.5, FARTHEST = 99.5;
    static final double REST_TIME = 0.7; // s
    static final double STEADY_TIME = 0.2; // s at the end of a step, for the steady error
    static final double BUZZ_TIME = 0.4;   // s at the end of a step where the motor shouldn't switch direction much

    // when to turn the motor off
    static final double MAX_TRAVEL = 120;       // ticks from forward
    static final double MAX_FAR_OVERSHOOT = 10; // ticks, more than this on a long move counts as not stable
    static final double STALL_POWER = 0.3, STALL_TIME = 0.3;
    static final double MIN_BATTERY = 11;       // V
    static final double MAX_DISAGREE = 5;       // deg
    static final double DISAGREE_LAG = 0.03;    // s, the encoders are read at slightly different times
    static final double DISAGREE_TIME = 0.15;   // s
    static final double MAX_LOOP = 0.2;         // s
    static final double MAX_TIME = 300;         // s
    static final double MAX_START_ANGLE = 45;   // deg
    static final double CENTER_SPEED = 15;      // ticks/s (~20 deg/s), going to forward at the start

    // s since the start when each part stops trying new gains
    static final double SEARCH_END = 75, ALL_SIZES_END = 185;
    static final double LAST_ANGLES_START = 268; // too late for the last part after this

    // the stops of the moves all around, in ticks. every one is passed in both directions
    static final double[] STOPS = {10.5, 31.5, 52.5, 73.5, 94.5, 94.5, 73.5, 52.5, 31.5, 10.5, -10.5, -31.5, -52.5, -73.5,
            -94.5, -94.5, -73.5, -52.5, -31.5, -10.5};
    static final int TURN_1 = 5, TURN_2 = 15; // where it changes direction: up, down, up
    static final double APPROACH = 4.5;       // ticks
    static final double GO_TIME = 0.55, APPROACH_TIME = 0.6; // s
    static final double FIRST_PUSH = 0.03, MOST_PUSH = 0.25, PUSH_RATE = 0.2; // power, power, power per s
    static final double MOST_QUIET = 40;      // ticks, how far from forward the kS steps can be

    static final double SEND_EVERY = 0.045; // s between telemetry updates, so sending doesn't slow the loop

    static LongSupplier clock = System::nanoTime;
    static File folder = new File("/sdcard/FIRST/turrettuning");

    static class Gains {
        final double kP, kD, kS;

        Gains(double kP, double kD, double kS) {
            this.kP = Math.min(kP, MAX_KP);
            this.kD = Math.min(kD, MAX_KD);
            this.kS = Math.min(kS, MAX_KS);
        }

        void apply() {
            Turret.kP = kP;
            Turret.kD = kD;
            Turret.kS = kS;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "kP %.4f  kD %.5f  kS %.3f", kP, kD, kS);
        }
    }

    // one step of the turret
    static class Step {
        final double began, from, target, length;
        double half = 0, topSpeed = 0;
        double settle = Double.NaN;  // s until it stays inside the tolerance
        double overshoot = 0;        // ticks
        double errorSum = 0;
        int errorCount = 0;
        int directionChanges = 0;    // of the motor near the end
        double lastPower = 0;
        final List<Double> swings = new ArrayList<>(); // how far past the target each time it crosses it
        private int side = 0;

        Step(double began, double from, double target, double length) {
            this.began = began;
            this.from = from;
            this.target = target;
            this.length = length;
        }

        void add(double now, double position, double velocity, double power) {
            topSpeed = Math.max(topSpeed, Math.abs(velocity));
            double t = now - began;
            double past = (position - target) * Math.signum(target - from);
            overshoot = Math.max(overshoot, past);

            if (Math.abs(past) < Turret.tolerance) {
                if (Double.isNaN(settle)) settle = t;
            } else {
                settle = Double.NaN;
            }

            if (t > length - STEADY_TIME) {
                errorSum += Math.abs(past);
                errorCount++;
            }
            if (t > length - BUZZ_TIME && Math.abs(power) > 0.03) {
                if (power * lastPower < 0) directionChanges++;
                lastPower = power;
            }

            // the first swing is the first overshoot
            int nowSide = past > 0 ? 1 : past < 0 ? -1 : side;
            if (nowSide != side && (side != 0 || nowSide > 0)) {
                side = nowSide;
                swings.add(0.0);
            }
            if (side != 0) {
                int last = swings.size() - 1;
                swings.set(last, Math.max(swings.get(last), Math.abs(past)));
            }
        }

        double steadyError() {
            return errorCount == 0 ? Double.NaN : errorSum / errorCount;
        }

        // each of the last three swings bigger than the one before
        boolean growing() {
            int n = swings.size();
            return n >= 3 && swings.get(n - 1) > 3 && swings.get(n - 1) > swings.get(n - 2) + 1
                    && swings.get(n - 2) > swings.get(n - 3) + 1;
        }

        boolean oscillating() {
            int big = 0;
            for (double swing : swings) if (swing > 2) big++;
            return big >= 4;
        }

        boolean buzzing() {
            return directionChanges >= 4;
        }
    }

    // one stop of the moves all around
    static class Stop {
        final double angle;             // ticks
        final int direction;            // it came from below (1) or above (-1)
        double startPower = Double.NaN; // least power that moved it
        double error = Double.NaN;      // ticks at rest, + = past the target
        double holdPower = Double.NaN;  // at rest
        double disagree = Double.NaN;   // deg between the two encoders at rest
        boolean buzzes = false;

        Stop(double angle, int direction) {
            this.angle = angle;
            this.direction = direction;
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "%.0f deg %s: moved at %.3f  off by %.1f deg  power %.3f  encoders %.1f deg%s",
                    Turret.ticksToDegrees(angle), direction > 0 ? "up" : "down", startPower, Turret.ticksToDegrees(error),
                    holdPower, disagree, buzzes ? "  buzzes" : "");
        }
    }

    private enum Move { GO, PUSH, APPROACH }

    // several steps with the same gains, for each size in turn
    static class Test {
        final String name;
        final Gains gains;
        final double[] sizes;        // ticks either side of forward
        final double near, far;      // maxPower and wrapPower
        final int count;             // steps of each size
        final List<Step> steps = new ArrayList<>();
        double lowestBattery = Double.POSITIVE_INFINITY;
        int buzzes = 0;              // steps that buzzed
        String problem = "";
        double center = 0;           // ticks, the steps are either side of this

        Test(String name, Gains gains, double near, double far, int count, double... sizes) {
            this.name = name;
            this.gains = gains;
            this.near = near;
            this.far = far;
            this.count = count;
            this.sizes = sizes;
        }

        double size() {
            return sizes[Math.min(steps.size() / count, sizes.length - 1)];
        }

        // this many steps that buzz isn't chance any more
        int mostBuzzes() {
            return (int) Math.ceil(count * sizes.length / 3.0);
        }

        boolean done() {
            return steps.size() >= count * sizes.length;
        }

        boolean stable() {
            return problem.isEmpty() && !steps.isEmpty();
        }

        // the steps of one size, on their own
        Test only(double size) {
            Test part = new Test(name, gains, near, far, count, size);
            for (Step step : steps) if (step.half == size) part.steps.add(step);
            part.problem = problem;
            part.lowestBattery = lowestBattery;
            part.buzzes = buzzes;
            return part;
        }

        int unsettled() {
            int n = 0;
            for (Step step : steps) if (Double.isNaN(step.settle)) n++;
            return n;
        }

        // steps that never settle count as the whole step
        double settle() {
            double sum = 0;
            for (Step step : steps) sum += Double.isNaN(step.settle) ? step.length : step.settle;
            return sum / steps.size();
        }

        double worstSettle() {
            double worst = 0;
            for (Step step : steps) worst = Math.max(worst, Double.isNaN(step.settle) ? step.length : step.settle);
            return worst;
        }

        double overshoot() {
            double worst = 0;
            for (Step step : steps) worst = Math.max(worst, step.overshoot);
            return worst;
        }

        double steadyError() {
            double worst = 0;
            for (Step step : steps) worst = Math.max(worst, step.steadyError());
            return worst;
        }

        double topSpeed() {
            double top = 0;
            for (Step step : steps) top = Math.max(top, step.topSpeed);
            return top;
        }

        // lower is better
        double cost() {
            if (!stable()) return Double.POSITIVE_INFINITY;
            double sum = 0;
            for (double size : sizes) {
                Test part = only(size);
                sum += part.settle() + 0.02 * part.overshoot()
                        + 0.2 * Math.max(0, part.steadyError() - Turret.tolerance)
                        + 0.3 * part.unsettled() / part.steps.size();
            }
            return sum / sizes.length + 0.1 * buzzes;
        }

        // one line per size
        List<String> rows() {
            List<String> rows = new ArrayList<>();
            for (double size : sizes) {
                Test part = only(size);
                if (part.steps.isEmpty()) continue;
                rows.add(String.format(Locale.US, "%s: %.0f deg  %s  power %.1f  settle %.2f s (worst %.2f)  overshoot %.1f"
                                + "  steady %.2f  %.0f ticks/s  %.1f V%s", name, Turret.ticksToDegrees(2 * size), gains,
                        size > NORMAL ? far : near, part.settle(), part.worstSettle(), part.overshoot(),
                        part.steadyError(), part.topSpeed(), lowestBattery,
                        !problem.isEmpty() ? "  " + problem : buzzes > 0 ? "  buzzed " + buzzes + "x" : ""));
            }
            if (rows.isEmpty()) rows.add(name + ": " + gains + "  " + problem);
            return rows;
        }
    }

    // changes one gain at a time, keeps going the same way while it helps
    static class Search {
        private final String[] order;
        Gains best;
        double bestCost;
        private Gains trying;
        private int gain = 0, gainsWithoutHelp = 0;
        private boolean up = true, helped = false;
        double mostKD = MAX_KD;

        Search(Gains start, double cost, String... order) {
            best = start;
            bestCost = cost;
            this.order = order;
        }

        // null when no change helps any more
        Gains next() {
            while (gainsWithoutHelp < order.length) {
                trying = change(best, order[gain], up);
                boolean same = trying.kP == best.kP && trying.kD == best.kD && trying.kS == best.kS;
                if (!same && trying.kD <= mostKD) return trying;
                turnAround();
            }
            return null;
        }

        void result(double cost) {
            if (cost < bestCost * 0.95) { // less than 5% is noise
                best = trying;
                bestCost = cost;
                helped = true;
                gainsWithoutHelp = 0;
            } else {
                turnAround();
            }
        }

        private void turnAround() {
            if (up && !helped) {
                up = false;
                return;
            }
            if (!helped) gainsWithoutHelp++;
            up = true;
            helped = false;
            gain = (gain + 1) % order.length;
        }

        private static Gains change(Gains g, String name, boolean up) {
            switch (name) {
                case "kP": return new Gains(up ? g.kP * 1.2 : g.kP / 1.2, g.kD, g.kS);
                case "kD": return new Gains(g.kP, up ? g.kD * 1.4 : g.kD / 1.4, g.kS);
                default: return new Gains(g.kP, g.kD, up ? g.kS * 1.2 : g.kS / 1.2);
            }
        }
    }

    private enum Part { CENTER, ANGLES, FIRST, SEARCH, KS, MORE_POWER, FAR_MOVES, ALL_FIRST, ALL_SIZES, SMALL_CHECK, OLD, NEW, LAST_ANGLES, DONE }

    private Turret turret;
    private Telemetry output;
    private RobotLogger log;
    private boolean liveViewBefore;

    private double oldKP, oldKD, oldKS, oldMaxPower, oldWrapPower;
    private Gains startGains, best;

    private Part part = Part.CENTER;
    private Search search;
    private int fixes = 0;
    private double mostKD = MAX_KD;  // more than this buzzed on small steps
    private int near = 0;            // of POWERS
    private int far = -1;            // of POWERS, highest that was stable on the longest move that was stable
    private int farTry = 0;
    private double farSize = FAR;
    private double[] sizes = {NORMAL}; // the ones that were stable. the shortest is last so it ends near forward

    private Test test, oldTest;
    private Step step;
    private String lastStep = "";
    private double lastSize = 0;     // of the step before
    private double restUntil = -1;   // motor off until then
    private int side = 1;

    private List<Stop> stops = new ArrayList<>(); // of the moves all around it's doing now
    private List<Stop> firstStops = stops;
    private Move move = Move.GO;
    private double moveBegan = 0, pushFrom = 0, stillPower = 0;

    private boolean running = false;
    private String ending = ""; // why it ended
    private double startTime = 0, now = 0, lastLoop = Double.NaN, lastSent = Double.NEGATIVE_INFINITY;
    private double stallSince = Double.NaN, stallPosition = 0;
    private double disagreeSince = Double.NaN;
    private double battery = Double.NaN, batteryTime = Double.NEGATIVE_INFINITY;
    private double loopTime = 0, longestLoop = 0;
    private int loops = 0;

    private final List<Test> tests = new ArrayList<>();
    private final List<String> rows = new ArrayList<>();

    // these two are replaced in the tests that run on a computer
    Telemetry makeOutput() { // not ftc dashboard, the log is already sent there
        return new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    RobotLogger makeLog() {
        return new RobotLogger(Alliance.RED); // it has to have one, the turret doesn't care
    }

    private static double seconds() {
        return clock.getAsLong() / 1e9;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        oldKP = Turret.kP;
        oldKD = Turret.kD;
        oldKS = Turret.kS;
        oldMaxPower = Turret.maxPower;
        oldWrapPower = Turret.wrapPower;
        startGains = best = new Gains(oldKP, oldKD, oldKS);
        turret = new Turret(hardwareMap);
        output = makeOutput();
        liveViewBefore = LiveView.enabled;
        LiveView.enabled = true;
        log = makeLog();
    }

    @Override
    public void init_loop() {
        now = seconds();
        read();
        String problem = whyNotStart();
        show(problem.isEmpty() ? "READY. The turret moves as soon as you press start" : "WON'T RUN: " + problem);
    }

    private String whyNotStart() {
        if (Math.abs(turret.getAbsoluteAngle()) > MAX_START_ANGLE
                || Math.abs(turret.getAngle()) > MAX_START_ANGLE + MAX_DISAGREE) return "point the shooter forward";
        if (Math.abs(turret.getAbsoluteCheck()) > MAX_DISAGREE) return "the two encoders disagree, restart the robot";
        if (!(battery >= MIN_BATTERY)) return "battery is too low";
        return "";
    }

    @Override
    public void start() {
        now = seconds();
        read();
        String problem = whyNotStart();
        if (!problem.isEmpty()) {
            end("didn't start: " + problem);
            return;
        }
        startTime = now;
        running = true;
        test = new Test("going to forward", startGains, POWERS[0], POWERS[0], 1, NORMAL);
        Turret.maxPower = Turret.wrapPower = POWERS[0];
        double from = turret.getPosition();
        step = new Step(now, from, 0, Math.abs(from) / CENTER_SPEED + 1);
        turret.setTarget(from);
    }

    // slides the target to forward instead of jumping there
    private void center(double position) {
        double t = now - step.began;
        turret.setTarget(Math.signum(step.from) * Math.max(0, Math.abs(step.from) - CENTER_SPEED * t));
        if (t < step.length) return;
        if (Math.abs(position) > 5) {
            end("it didn't get to forward");
            return;
        }
        part = Part.ANGLES;
        beginAngles(startGains);
    }

    @Override
    public void loop() {
        if (running) {
            try {
                tune();
            } catch (RuntimeException e) {
                end("error: " + e);
            }
        }
        if (running) {
            show(String.format(Locale.US, "%.0f s, test %d: %s, %.0f deg steps, power %.1f. b = motor off", now - startTime,
                    tests.size() + 1, test.name, Turret.ticksToDegrees(test.sizes[0] == APPROACH ? APPROACH : 2 * test.size()),
                    test.size() > NORMAL ? test.far : test.near));
        } else {
            now = seconds();
            show("MOTOR OFF: " + ending);
        }
    }

    @Override
    public void stop() {
        if (running) end("stopped");
        if (turret != null) turret.stop();
        LiveView.enabled = liveViewBefore;
    }

    // both encoders and the battery. periodic() also sends the motor power (0 unless a step is running)
    private void read() {
        turret.periodic();
        turret.readAbsolute();
        if (now - batteryTime > 0.25 || Double.isNaN(battery)) {
            batteryTime = now;
            battery = batteryVoltage();
        }
    }

    private void tune() {
        now = seconds();
        loopTime = Double.isNaN(lastLoop) ? 0 : now - lastLoop;
        lastLoop = now;
        loops++;
        longestLoop = Math.max(longestLoop, loopTime);
        if (loopTime > MAX_LOOP) {
            end(String.format(Locale.US, "a loop took %.0f ms", loopTime * 1000));
            return;
        }

        read();
        double position = turret.getPosition(), power = turret.getPower();
        String problem = whyTurnOff(position, power);
        if (!problem.isEmpty()) {
            test.problem = problem;
            addResult();
            end(problem);
            return;
        }

        if (restUntil > 0) {
            if (now >= restUntil) {
                restUntil = -1;
                nextStep();
            }
            return;
        }

        if (part == Part.CENTER) {
            center(position);
            return;
        }
        if (part == Part.ANGLES || part == Part.LAST_ANGLES) {
            angles(position, power);
            return;
        }

        test.lowestBattery = Math.min(test.lowestBattery, battery);
        step.add(now, position, turret.getVelocity(), power);
        if (step.growing()) {
            test.problem = "swings growing";
            addResult();
            end("the swings were growing");
        } else if (step.oscillating()) {
            finishTest("oscillates");
        } else if (now - step.began >= step.length && Math.abs(step.from - step.target) > 5 && Math.abs(position - step.from) < 1) {
            test.problem = "didn't move";
            addResult();
            end("it was pushing but not moving"); // too gently for the stall check
        } else if (now - step.began >= step.length) {
            lastStep = String.format(Locale.US, "%.0f deg: settle %s  overshoot %.1f  steady %.2f",
                    Turret.ticksToDegrees(2 * step.half), Double.isNaN(step.settle) ? "never"
                            : String.format(Locale.US, "%.2f s", step.settle), step.overshoot, step.steadyError());
            // only checked once it's back at the target. turning the motor off mid swing lets it coast further
            if (step.half > NORMAL && step.overshoot > MAX_FAR_OVERSHOOT) {
                finishTest("overshoots too much");
                return;
            }
            if (step.buzzing()) test.buzzes++;
            if (test.buzzes >= test.mostBuzzes()) {
                finishTest("buzzes");
                return;
            }
            // the first step of each size didn't start from the other side, so it isn't scored
            if (step.half == lastSize) test.steps.add(step);
            lastSize = step.half;
            if (test.done()) finishTest("");
            else nextStep();
        }
    }

    // empty if everything's fine
    private String whyTurnOff(double position, double power) {
        if (gamepad1.b) return "b was pressed";
        if (now - startTime > MAX_TIME) return "it took 5 minutes";
        if (!(Math.abs(position) <= MAX_TRAVEL)) return "it went too far";
        if (step != null && turret.isEnabled() && Math.abs(position - step.target) > Math.abs(step.from - step.target) + 10) {
            return "it moved the wrong way";
        }
        if (!(battery >= MIN_BATTERY)) return String.format(Locale.US, "battery is at %.1f V", battery);

        if (Math.abs(power) <= STALL_POWER || Double.isNaN(stallSince) || Math.abs(position - stallPosition) > 1) {
            stallSince = now;
            stallPosition = position;
        } else if (now - stallSince >= STALL_TIME) {
            return "it was pushing but not moving";
        }

        double limit = MAX_DISAGREE + DISAGREE_LAG * Math.abs(Turret.ticksToDegrees(turret.getVelocity()));
        if (Math.abs(turret.getAbsoluteCheck()) <= limit) {
            disagreeSince = Double.NaN;
        } else {
            if (Double.isNaN(disagreeSince)) disagreeSince = now;
            if (now - disagreeSince >= DISAGREE_TIME) return "the two encoders disagree";
        }
        return "";
    }

    private void beginAngles(Gains gains) {
        test = new Test("all around", gains, POWERS[0], POWERS[0], 1, APPROACH);
        gains.apply();
        Turret.maxPower = Turret.wrapPower = POWERS[0];
        stops = new ArrayList<>();
        nextStop();
    }

    private void nextStop() {
        int i = stops.size();
        Stop stop = new Stop(STOPS[i], i < TURN_1 || i >= TURN_2 ? 1 : -1);
        stops.add(stop);
        go(Move.GO, stop.angle - stop.direction * APPROACH, GO_TIME);
    }

    private void go(Move next, double target, double length) {
        move = next;
        moveBegan = now;
        step = new Step(now, turret.getPosition(), target, length);
        turret.setTarget(target);
    }

    private void angles(double position, double power) {
        Stop stop = stops.get(stops.size() - 1);
        double t = now - moveBegan;
        switch (move) {
            case GO:
                if (t < GO_TIME) return;
                if (part == Part.LAST_ANGLES) {
                    go(Move.APPROACH, stop.angle, APPROACH_TIME);
                    return;
                }
                move = Move.PUSH;
                moveBegan = now;
                pushFrom = position;
                stillPower = 0;
                turret.setOpenLoopPower(stop.direction * FIRST_PUSH);
                return;
            case PUSH:
                double moved = (position - pushFrom) * stop.direction;
                if (moved < 1) stillPower = Math.abs(power);
                double push = FIRST_PUSH + PUSH_RATE * t;
                if (Math.abs(moved) < 2 && push < MOST_PUSH) {
                    turret.setOpenLoopPower(stop.direction * push);
                    return;
                }
                if (Math.abs(moved) < 2) {
                    end("it was pushing but not moving");
                    return;
                }
                // right after changing direction it's only the slack in the gears that moves
                int i = stops.size() - 1;
                if (i != TURN_1 && i != TURN_2) stop.startPower = stillPower;
                go(Move.APPROACH, stop.angle, APPROACH_TIME);
                return;
            default:
                step.add(now, position, turret.getVelocity(), power);
                if (t < APPROACH_TIME) return;
                stop.error = (position - stop.angle) * stop.direction;
                stop.holdPower = power;
                stop.disagree = turret.getAbsoluteCheck();
                stop.buzzes = step.buzzing();
                if (log != null) log.text("Turret Tuning/Stop", stop.toString());
                lastStep = stop.toString();
                if (stops.size() < STOPS.length) nextStop();
                else afterAngles();
        }
    }

    private void afterAngles() {
        if (part == Part.LAST_ANGLES) {
            finish(best, "done");
            return;
        }
        firstStops = stops;
        part = Part.FIRST;
        begin(new Test("start", startGains, POWERS[near], POWERS[near], 4, NORMAL));
    }

    // enough that kP + kS moves it from 1.5 ticks away (the closest it can stop outside the tolerance) at every angle
    private double kSNeeded(double kP) {
        double most = 0;
        for (Stop stop : firstStops) if (stop.startPower > most) most = stop.startPower;
        return Math.max(startGains.kS, most * 1.05 - kP * 0.75);
    }

    // where it moved with the least power, so where a high kS buzzes first
    private double quietAngle() {
        Stop quiet = null;
        for (Stop stop : firstStops) {
            if (Math.abs(stop.angle) > MOST_QUIET || Double.isNaN(stop.startPower)) continue;
            if (quiet == null || stop.startPower < quiet.startPower) quiet = stop;
        }
        return quiet == null ? 0 : Math.rint(quiet.angle);
    }

    private void begin(Test next) {
        test = next;
        test.gains.apply();
        Turret.maxPower = test.near;
        Turret.wrapPower = test.far;
        if (restUntil < 0) nextStep();
    }

    private static double timeFor(double size) {
        return size == SMALL ? 0.7 : size == NORMAL ? 0.9 : size == FAR ? 1.6 : 2.4;
    }

    private void nextStep() {
        side = -side;
        double size = test.size(), target = test.center + side * size;
        double length = Math.abs(target - turret.getPosition()) > 1.2 * 2 * size + 5 ? Math.max(2, timeFor(size)) : timeFor(size);
        step = new Step(now, turret.getPosition(), target, length);
        step.half = size;
        turret.setTarget(target);
    }

    private void addResult() {
        tests.add(test);
        rows.addAll(test.rows());
        if (log != null) for (String row : test.rows()) log.text("Turret Tuning/Test result", row);
    }

    private void finishTest(String problem) {
        test.problem = problem;
        addResult();
        if (!problem.isEmpty()) {
            turret.stop(); // let it come to rest before the next gains
            restUntil = now + REST_TIME;
            lastSize = 0;
        }
        next();
    }

    // picks the next test from how the last one went
    private void next() {
        double cost = test.cost();
        switch (part) {
            case FIRST:
                if (!test.stable()) {
                    fix();
                    return;
                }
                fixes = 0;
                search = new Search(test.gains, cost, "kD", "kP");
                part = Part.SEARCH;
                break;
            case SEARCH:
            case ALL_SIZES:
                search.result(cost);
                break;
            case KS:
                if (!test.stable()) {
                    fix();
                    return;
                }
                best = test.gains;
                if (fixes > 0) mostKD = best.kD * 1.01;
                fixes = 0;
                part = Part.MORE_POWER;
                morePower();
                return;
            case MORE_POWER:
                if (!test.stable()) near--; // stay at the last power that was stable
                if (test.stable() && near < MOST_NEAR) {
                    morePower();
                } else {
                    part = Part.FAR_MOVES;
                    farMove();
                }
                return;
            case FAR_MOVES:
                afterFarMove();
                return;
            case ALL_FIRST:
                search = new Search(best, cost, "kP", "kD");
                search.mostKD = mostKD;
                part = Part.ALL_SIZES;
                break;
            case SMALL_CHECK:
                if (!test.stable()) {
                    fix();
                    return;
                }
                best = test.gains;
                part = Part.OLD;
                begin(allSizes("old gains", startGains, 4));
                return;
            case OLD:
                oldTest = test;
                part = Part.NEW;
                fixes = 0;
                begin(allSizes("new gains", best, 4));
                return;
            case NEW:
                if (!test.stable() && fixes < 3 && now - startTime < LAST_ANGLES_START - 15) {
                    fixes++;
                    best = new Gains(best.kP / 1.2, best.kD, best.kS);
                    begin(allSizes("new gains", best, 4));
                } else if (!test.stable()) end("the new gains weren't stable the second time");
                else if (test.cost() >= oldTest.cost() && best.kS <= startGains.kS) finish(startGains, "done, the old gains were as good");
                else if (now - startTime > LAST_ANGLES_START) finish(best, "done, no time for the last moves all around");
                else {
                    part = Part.LAST_ANGLES;
                    beginAngles(best);
                }
                return;
            default:
                return;
        }

        double limit = part == Part.SEARCH ? SEARCH_END : ALL_SIZES_END;
        Gains gains = now - startTime < limit ? search.next() : null;
        if (gains != null) {
            if (part == Part.ALL_SIZES) begin(allSizes("all sizes", gains, 2));
            else begin(new Test("normal steps", gains, POWERS[near], POWERS[near], 4, NORMAL));
            return;
        }

        best = search.best;
        if (part == Part.SEARCH) {
            part = Part.KS;
            begin(smallSteps(new Gains(best.kP, best.kD, kSNeeded(best.kP))));
        } else {
            part = Part.SMALL_CHECK;
            begin(smallSteps(best));
        }
    }

    // the gains it wants to use aren't stable: swinging needs more kD, buzzing needs less. a high kS buzzes too, but
    // it's what gets the turret through the places with more friction, so that only goes down after kD
    private void fix() {
        fixes++;
        if (fixes > 8) {
            end("no stable gains found");
            return;
        }
        Gains g = test.gains;
        Gains next;
        if (test.problem.equals("oscillates")) next = new Gains(g.kP, g.kD * 1.4, g.kS);
        else if (g.kD <= LEAST_KD && g.kS > startGains.kS * 1.01) next = new Gains(g.kP, g.kD, Math.max(startGains.kS, g.kS / 1.12));
        else next = new Gains(g.kP, g.kD / 1.4, g.kS);
        Test again = new Test(test.name, next, test.near, test.far, test.count, test.sizes);
        again.center = test.center;
        begin(again);
    }

    private Test smallSteps(Gains gains) {
        Test small = new Test("small steps", gains, POWERS[near], POWERS[near], 4, SMALL);
        small.center = quietAngle();
        return small;
    }

    private Test allSizes(String name, Gains gains, int count) {
        return new Test(name, gains, POWERS[near], POWERS[Math.max(near, far)], count, sizes);
    }

    private void morePower() {
        near++;
        begin(new Test("more power", best, POWERS[near], POWERS[near], 4, NORMAL));
    }

    private void farMove() {
        begin(new Test("far moves", best, POWERS[Math.min(near, farTry)], POWERS[farTry], 4, farSize));
    }

    // up in power, then on to the longer move. stops at the first thing that isn't stable
    private void afterFarMove() {
        boolean good = test.stable() && test.unsettled() <= 1;
        // swings too much: less kP. buzzes: less kD
        if (!test.stable() && fixes < 5) {
            fixes++;
            best = test.problem.equals("buzzes") ? new Gains(best.kP, best.kD / 1.2, best.kS)
                    : new Gains(best.kP / 1.2, best.kD, best.kS);
            farMove();
            return;
        }
        int most = farSize == FAR ? POWERS.length - 1 : far; // the longest move doesn't go over what the shorter one did
        if (good && farTry < most) {
            farTry++;
            farMove();
            return;
        }
        int reached = good ? farTry : farTry - 1;
        if (reached >= 0) {
            far = reached;
            sizes = farSize == FAR ? new double[]{FAR, NORMAL} : new double[]{FAR, FARTHEST, NORMAL};
            if (farSize == FAR) {
                farSize = FARTHEST;
                farTry = 0;
                farMove();
                return;
            }
        }
        fixes = 0;
        part = Part.ALL_FIRST;
        begin(allSizes("all sizes", best, 2));
    }

    private void finish(Gains gains, String why) {
        turret.stop();
        running = false;
        part = Part.DONE;
        best = gains;
        best.apply();
        Turret.maxPower = POWERS[near];
        Turret.wrapPower = oldWrapPower;
        ending = why + ". live now, copy into Turret.java: " + best + "  maxPower " + Turret.maxPower
                + ". stable up to wrapPower " + (far < 0 ? "none" : POWERS[far]);
        save();
    }

    // motor off, old gains back
    private void end(String why) {
        turret.stop();
        running = false;
        ending = why;
        Turret.kP = oldKP;
        Turret.kD = oldKD;
        Turret.kS = oldKS;
        Turret.maxPower = oldMaxPower;
        Turret.wrapPower = oldWrapPower;
        if (Math.abs(turret.getAngle()) > 45) ending += ". TURN THE SHOOTER FORWARD BY HAND before restarting the robot";
        save();
    }

    private double batteryVoltage() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0 && (Double.isNaN(lowest) || voltage < lowest)) lowest = voltage;
        }
        return lowest;
    }

    // the log gets every loop, telemetry about 20 a second
    private void show(String doing) {
        String mode = turret.isEnabled() ? "STEPPING" : "OFF";
        double size = running ? 2 * test.size() : 0;
        if (log != null) {
            log.number("Turret Tuning/Target", turret.getTarget());
            log.number("Turret Tuning/Position", turret.getPosition());
            log.number("Turret Tuning/Error", turret.getError());
            log.number("Turret Tuning/Velocity", turret.getVelocity());
            log.number("Turret Tuning/Power", turret.getPower());
            log.number("Turret Tuning/Angle (deg)", turret.getAngle());
            log.number("Turret Tuning/Abs angle (deg)", turret.getAbsoluteAngle());
            log.number("Turret Tuning/Encoders disagree (deg)", turret.getAbsoluteCheck());
            log.number("Turret Tuning/kP", Turret.kP);
            log.number("Turret Tuning/kD", Turret.kD);
            log.number("Turret Tuning/kS", Turret.kS);
            log.number("Turret Tuning/Max power", Turret.maxPower);
            log.number("Turret Tuning/Wrap power", Turret.wrapPower);
            log.number("Turret Tuning/Step size", size);
            log.number("Turret Tuning/Battery (V)", battery);
            log.number("Turret Tuning/Loop time (ms)", loopTime * 1000);
            log.number("Turret Tuning/Tests", tests.size());
            log.text("Turret Tuning/Mode", mode);
            log.text("Turret Tuning/Last step", lastStep);
            log.text("Turret Tuning/Ending", ending);
        }
        if (now - lastSent < SEND_EVERY) return;
        lastSent = now;
        if (log != null) log.text("Turret Tuning/Doing", doing);

        output.addLine(doing);
        output.addData("Target", turret.getTarget());
        output.addData("Position", turret.getPosition());
        output.addData("Error", turret.getError());
        output.addData("Power", turret.getPower());
        output.addData("Velocity", turret.getVelocity());
        output.addData("Angle (deg)", turret.getAngle());
        output.addData("Mode", mode);
        output.addData("Gains", new Gains(Turret.kP, Turret.kD, Turret.kS).toString());
        output.addData("Max power", Turret.maxPower);
        output.addData("Step size", size);
        output.addData("Last step", lastStep);
        output.addData("Abs angle (deg)", turret.getAbsoluteAngle());
        output.addData("Encoders disagree (deg)", turret.getAbsoluteCheck());
        output.addData("Battery (V)", battery);
        for (int i = Math.max(0, rows.size() - 6); i < rows.size(); i++) output.addLine(rows.get(i));
        output.update();
    }

    private void save() {
        folder.mkdirs();
        String name = "turret-" + System.currentTimeMillis();
        try (PrintWriter out = new PrintWriter(new File(folder, name + "-angles.csv"))) {
            out.println("when,angle_deg,direction,power_to_move,error_deg,power_at_rest,encoders_disagree_deg,buzzes");
            saveStops(out, "before", firstStops);
            if (stops != firstStops) saveStops(out, "after", stops);
        } catch (IOException e) {
            ending += " (couldn't save the angles)";
        }
        File file = new File(folder, name + "-tests.csv");
        try (PrintWriter out = new PrintWriter(file)) {
            out.println("test,step_ticks,kP,kD,kS,max_power,wrap_power,steps,settle_s,worst_settle_s,unsettled,"
                    + "worst_overshoot,worst_steady_error,top_speed,lowest_battery,buzzes,problem");
            for (Test t : tests) {
                for (double size : t.sizes) {
                    Test p = t.only(size);
                    out.println(String.format(Locale.US, "%s,%.0f,%.5f,%.6f,%.4f,%.1f,%.1f,%d,%.3f,%.3f,%d,%.2f,%.2f,%.0f,%.2f,%d,%s",
                            t.name, 2 * size, t.gains.kP, t.gains.kD, t.gains.kS, t.near, t.far, p.steps.size(), p.settle(),
                            p.worstSettle(), p.unsettled(), p.overshoot(), p.steadyError(), p.topSpeed(), p.lowestBattery,
                            t.buzzes, t.problem));
                }
            }
            out.println("ended," + ending.replace(',', ';'));
            out.println(String.format(Locale.US, "loops,%d,average ms,%.1f,longest ms,%.1f", loops,
                    loops == 0 ? 0 : (now - startTime) / loops * 1000, longestLoop * 1000));
        } catch (IOException e) {
            ending += " (couldn't save the results)";
        }
    }

    private static void saveStops(PrintWriter out, String when, List<Stop> stops) {
        for (Stop s : stops) {
            out.println(String.format(Locale.US, "%s,%.1f,%d,%.3f,%.2f,%.3f,%.2f,%b", when, Turret.ticksToDegrees(s.angle),
                    s.direction, s.startPower, Turret.ticksToDegrees(s.error), s.holdPower, s.disagree, s.buzzes));
        }
    }

    // for the tests that run on a computer
    List<Stop> getFirstStops() {
        return firstStops;
    }

    List<Stop> getStops() {
        return stops;
    }

    boolean isRunning() {
        return running;
    }

    String getEnding() {
        return ending;
    }

    List<Test> getTests() {
        return tests;
    }
}
