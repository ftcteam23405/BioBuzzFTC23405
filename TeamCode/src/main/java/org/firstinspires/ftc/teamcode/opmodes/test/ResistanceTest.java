package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.RobotLogger;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.List;
import java.util.Locale;

// how much drag the intake and transfer have. run it with NO balls loaded and hands clear, it takes about a
// minute: press start and it spins the intake, then the front of the transfer. only those two motors ever get power (it
// doesn't make a Robot, so the turret, shooter and drive never move)
//
// each motor warms up, then runs at a few fixed voltages, then has its power cut and coasts to a stop. that
// repeats a few times. with nothing loaded and the speed steady, all of the motor's torque is going into drag:
//   amps       more = more drag. needs no encoder. compare a motor to itself over time. intake vs transfer amps
//              only compare fairly if both are the same kind of motor (the gear ratio doesn't matter)
//   coast time shorter = more drag. needs that motor's encoder cable plugged in
//
// the motor gets the same VOLTAGE every time (power = volts / battery), so a fuller battery doesn't look like drag
//
// results: on the driver station against the last and first run, and in the normal robot log for AdvantageScope:
//   Resistance/Intake/...        everything from this run, live
//   ResistanceHistory/...        every run so far as one graph, at the end of the log. one step = one run
@Configurable
@Config
@TeleOp(name = "Resistance Test")
public class ResistanceTest extends LinearOpMode {

    // only used to turn amps into torque, change it if a motor gets swapped for another kind. numbers are the 12 V
    // datasheet ones: torque per amp = stall torque / (stall amps - no load amps)
    public enum MotorModel {
        UNKNOWN(0, 0),
        GOBILDA_YELLOW_JACKET(0.1442 / (9.2 - 0.25), 0.25), // every ratio is the same motor inside
        REV_HD_HEX(0.105 / (8.5 - 0.4), 0.4);

        final double newtonMetersPerAmp, bareAmps; // bareAmps = what it draws spinning with nothing attached

        MotorModel(double newtonMetersPerAmp, double bareAmps) {
            this.newtonMetersPerAmp = newtonMetersPerAmp;
            this.bareAmps = bareAmps;
        }
    }

    public static MotorModel intakeMotor = MotorModel.GOBILDA_YELLOW_JACKET; // both are goBILDA 5203
    public static MotorModel transferMotor = MotorModel.GOBILDA_YELLOW_JACKET;

    // the last one is the one that gets compared between runs. keep it under what a low battery can give
    public static double lowVolts = 4, middleVolts = 7, topVolts = 10;
    public static int repeats = 3;
    public static double warmupSeconds = 3;
    public static double settleSeconds = 0.7;  // after changing the voltage, before measuring
    public static double measureSeconds = 1.3;
    public static double maxCoastSeconds = 4;
    public static double jamAmps = 5;          // more than this for jamSeconds = jammed, stop testing that motor
    public static double jamSeconds = 0.4;

    private static final String TAG = "ResistanceTest";
    private static final double MIN_AMPS = 0.1; // even a bare motor draws more, so less = no power is getting to it
    private static final double TICKS_PER_MOTOR_REV = 28; // both motor models above, before the gearbox
    private static final File HISTORY = new File(AppUtil.FIRST_FOLDER, "resistance-history.csv");
    private static final String HISTORY_HEADER =
            "date,top_volts,intake_amps,intake_coast_s,transfer_amps,transfer_coast_s";
    private static final int HISTORY_COLUMNS = 6;

    private JoinedTelemetry joinedTelemetry;
    private RobotLogger log;
    private VoltageSensor battery;
    private final ElapsedTime clock = new ElapsedTime();

    // one stretch at a fixed voltage. ticksPerSecond is NaN without an encoder
    private static class Step {
        double volts, amps, ticksPerSecond;
    }

    // everything for one motor. NaN = couldn't be measured
    private static class Result {
        final String name;
        boolean encoder = false, jammed = false, notRunning = false, lowBattery = false;
        double amps = Double.NaN;       // at topVolts, average of the repeats
        double ampsSpread = Double.NaN; // biggest repeat - smallest. a change smaller than this means nothing
        double ticksPerSecond = Double.NaN, coastSeconds = Double.NaN, coastShape = Double.NaN;
        double torque = Double.NaN, watts = Double.NaN;

        Result(String name) {
            this.name = name;
        }
    }

    @Override
    public void runOpMode() {
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // made for their motor directions, so + is the way they normally run
        new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        DcMotorEx intakeDevice = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transferDevice = hardwareMap.get(DcMotorEx.class, "transferFront");
        battery = hardwareMap.voltageSensor.iterator().next();
        log = new RobotLogger(Alliance.RED); // the alliance doesn't matter here

        while (opModeInInit()) {
            joinedTelemetry.addLine("Resistance test: spins the intake, then the transfer, for about a minute.");
            joinedTelemetry.addLine("Take all balls out and keep hands clear, then press start.");
            if (transfer.ballAtFront() || transfer.ballAtBack())
                joinedTelemetry.addLine("WARNING: a laser sees a ball in the transfer");
            joinedTelemetry.addData("Battery (V)", battery.getVoltage());
            joinedTelemetry.update();
            sleep(100);
        }
        if (!opModeIsActive()) return;

        Result intakeResult = test("Intake", intakeDevice, intakeMotor);
        Result transferResult = test("Transfer", transferDevice, transferMotor);
        if (!opModeIsActive()) return; // stopped early, don't save half a test

        List<double[]> history = readHistory();
        // a motor that couldn't reach topVolts is left blank, or its lower amps would look like less drag
        double[] run = {topVolts,
                intakeResult.lowBattery ? Double.NaN : intakeResult.amps,
                intakeResult.lowBattery ? Double.NaN : intakeResult.coastSeconds,
                transferResult.lowBattery ? Double.NaN : transferResult.amps,
                transferResult.lowBattery ? Double.NaN : transferResult.coastSeconds};
        boolean measured = !Double.isNaN(run[1]) || !Double.isNaN(run[3]);
        boolean saved = measured && saveHistory(run);
        history.add(run);
        logHistory(history);

        while (opModeIsActive()) {
            showResult(intakeResult, history, 1);
            showResult(transferResult, history, 3);
            // only fair between two motors of the same kind
            if (intakeMotor == transferMotor && intakeResult.torque > 0 && transferResult.torque > 0)
                joinedTelemetry.addLine(String.format(Locale.US, "Transfer has %.1fx the intake's drag",
                        transferResult.torque / intakeResult.torque));
            joinedTelemetry.addLine(saved ? "Saved. Press stop." : !measured ? "Nothing to save. Press stop."
                    : "COULDN'T SAVE this run to the history file");
            joinedTelemetry.update();
            sleep(250);
        }
    }

    private Result test(String name, DcMotorEx motor, MotorModel model) {
        Result result = new Result(name);
        String path = "Resistance/" + name + "/";
        DcMotor.ZeroPowerBehavior normalStop = motor.getZeroPowerBehavior();
        double[] levels = {lowVolts, middleVolts, topVolts};
        List<Double> amps = new ArrayList<>(), speeds = new ArrayList<>();
        List<Double> coasts = new ArrayList<>(), shapes = new ArrayList<>();

        // the type picked in the robot configuration. often just "goBILDA 5202/3/4", which doesn't say the ratio
        log.text(path + "ConfiguredType", motor.getMotorType().getName());
        log.text(path + "MotorModel", model.name());

        try {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // plain power, no speed control

            show(name + ": warming up");
            int before = motor.getCurrentPosition();
            Step warmup = run(path, motor, topVolts, 0, warmupSeconds, false);
            result.encoder = Math.abs(motor.getCurrentPosition() - before) > TICKS_PER_MOTOR_REV;
            log.bool(path + "EncoderWorks", result.encoder);
            result.jammed = warmup == null && opModeIsActive();

            for (int i = 1; i <= repeats && !result.jammed && opModeIsActive(); i++) {
                show(String.format(Locale.US, "%s: test %d of %d", name, i, repeats));
                log.number(path + "Repeat", i);

                for (int level = 0; level < levels.length && !result.jammed; level++) {
                    Step step = run(path, motor, levels[level], settleSeconds, measureSeconds, result.encoder);
                    if (!opModeIsActive()) return result;
                    result.jammed = step == null;
                    if (result.jammed) break;

                    String at = path + new String[]{"Low", "Middle", "Top"}[level];
                    log.number(at + "/Volts", step.volts);
                    log.number(at + "/Amps", step.amps);
                    if (result.encoder) log.number(at + "/TicksPerSecond", step.ticksPerSecond);
                    if (level == levels.length - 1) {
                        amps.add(step.amps);
                        speeds.add(step.ticksPerSecond);
                        if (step.volts < 0.97 * levels[level]) result.lowBattery = true;
                    }
                }
                if (result.jammed) break;

                // still at topVolts from the last step
                if (result.encoder) {
                    double[] coast = coast(path, motor, normalStop);
                    if (coast != null) {
                        coasts.add(coast[0]);
                        shapes.add(coast[1]);
                    }
                } else {
                    motor.setPower(0);
                    sleep(1000);
                }
            }
        } finally {
            motor.setPower(0);
            motor.setZeroPowerBehavior(normalStop);
            log.number(path + "Power", 0);
        }

        log.bool(path + "Jammed", result.jammed);
        if (result.jammed || amps.isEmpty()) return result;
        result.notRunning = mean(amps) < MIN_AMPS;
        log.bool(path + "NotRunning", result.notRunning);
        if (result.notRunning) return result;

        result.amps = mean(amps);
        result.ampsSpread = Collections.max(amps) - Collections.min(amps);
        result.ticksPerSecond = mean(speeds);
        result.coastSeconds = median(coasts);
        result.coastShape = median(shapes);
        if (model != MotorModel.UNKNOWN) {
            // at the motor itself, before its gearbox, so the gearbox's own drag is counted too
            result.torque = Math.max(0, result.amps - model.bareAmps) * model.newtonMetersPerAmp;
            result.watts = result.torque * result.ticksPerSecond / TICKS_PER_MOTOR_REV * 2 * Math.PI;
        }

        log.number(path + "Result/Amps", result.amps);
        log.number(path + "Result/AmpsSpread", result.ampsSpread);
        log.bool(path + "Result/LowBattery", result.lowBattery);
        logIfMeasured(path + "Result/TicksPerSecond", result.ticksPerSecond);
        logIfMeasured(path + "Result/CoastSeconds", result.coastSeconds);
        logIfMeasured(path + "Result/CoastShape", result.coastShape);
        logIfMeasured(path + "Result/TorqueNm", result.torque);
        logIfMeasured(path + "Result/DragWatts", result.watts);
        return result;
    }

    // holds a voltage and averages everything after the settle time. null = jammed or stopped, and the motor is off
    private Step run(String path, DcMotorEx motor, double volts, double settle, double measure, boolean encoder) {
        double power = Math.min(1, volts / battery.getVoltage());
        motor.setPower(power);
        log.number(path + "Power", power);

        double start = clock.seconds(), lastOk = start;
        double ampsSum = 0, voltsSum = 0, firstTime = 0, lastTime = 0;
        int samples = 0, firstTicks = 0, lastTicks = 0;

        while (opModeIsActive()) {
            double now = clock.seconds();
            int ticks = encoder ? motor.getCurrentPosition() : 0;
            double amps = Math.abs(motor.getCurrent(CurrentUnit.AMPS));
            double applied = power * battery.getVoltage();
            log.number(path + "Amps", amps);
            log.number(path + "Volts", applied);
            if (encoder) log.number(path + "Ticks", ticks);

            // starting up takes a lot of current for a moment, a jam keeps taking it
            if (amps < jamAmps) lastOk = now;
            if (now - lastOk > jamSeconds) break;

            if (now - start >= settle) {
                if (samples == 0) {
                    firstTime = now;
                    firstTicks = ticks;
                }
                lastTime = now;
                lastTicks = ticks;
                ampsSum += amps;
                voltsSum += applied;
                samples++;
            }

            if (now - start >= settle + measure && samples > 1) {
                Step step = new Step();
                step.amps = ampsSum / samples;
                step.volts = voltsSum / samples;
                step.ticksPerSecond = encoder
                        ? Math.abs(lastTicks - firstTicks) / (lastTime - firstTime) : Double.NaN;
                return step;
            }
        }
        motor.setPower(0);
        return null;
    }

    // cuts the power and lets the motor spin down on its own. returns {seconds to stop, shape}, null if it was stopped
    // or never came to rest. shape = how much of the coasting distance was covered in the first half of the time:
    // about 0.7 if the drag is the same at every speed (rubbing, tight belt), closer to 1 the more it grows with speed
    private double[] coast(String path, DcMotorEx motor, DcMotor.ZeroPowerBehavior normalStop) {
        List<Double> times = new ArrayList<>();
        List<Integer> positions = new ArrayList<>();

        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // BRAKE would stop it, not the drag
        double start = clock.seconds(), lastMove = 0;
        int startTicks = motor.getCurrentPosition(), last = startTicks;
        motor.setPower(0);
        log.number(path + "Power", 0);

        boolean stopped = false;
        while (opModeIsActive() && !stopped && clock.seconds() - start < maxCoastSeconds) {
            double t = clock.seconds() - start;
            int ticks = motor.getCurrentPosition();
            log.number(path + "Ticks", ticks);
            times.add(t);
            positions.add(Math.abs(ticks - startTicks));
            if (ticks != last) lastMove = t;
            last = ticks;
            stopped = t - lastMove > 0.3;
        }
        motor.setZeroPowerBehavior(normalStop);
        if (!stopped) return null;

        // within a tick of the end counts as stopped, so an encoder flickering on an edge doesn't stretch it
        int distance = positions.get(positions.size() - 1);
        if (distance < TICKS_PER_MOTOR_REV) return null;
        double stopTime = timeAt(times, positions, distance - 1);
        int half = 0;
        while (times.get(half) < stopTime / 2) half++;
        double shape = (double) positions.get(half) / distance;

        log.number(path + "CoastSeconds", stopTime);
        log.number(path + "CoastShape", shape);
        return new double[]{stopTime, shape};
    }

    private static double timeAt(List<Double> times, List<Integer> positions, int distance) {
        int i = 0;
        while (positions.get(i) < distance) i++;
        return times.get(i);
    }

    private void show(String line) {
        joinedTelemetry.addLine(line);
        joinedTelemetry.update();
    }

    // column = where this motor's amps are in a history row, its coast time is the next one
    private void showResult(Result r, List<double[]> history, int column) {
        joinedTelemetry.addLine("--- " + r.name + " ---");
        if (r.jammed) {
            joinedTelemetry.addLine("JAMMED: drew over " + jamAmps + " A, so it was stopped. Check for a ball or a bind");
            return;
        }
        if (r.notRunning) {
            joinedTelemetry.addLine("NOT RUNNING: it drew no current. Check its power cable and port");
            return;
        }

        joinedTelemetry.addLine(String.format(Locale.US, "Drag: %.2f A (repeats within %.2f A)", r.amps, r.ampsSpread));
        joinedTelemetry.addLine(compare(history, column, "%.2f A", r.ampsSpread));
        if (!Double.isNaN(r.torque))
            joinedTelemetry.addLine(String.format(Locale.US, "Torque lost: %.1f N mm at the motor", r.torque * 1000));
        if (!Double.isNaN(r.watts))
            joinedTelemetry.addLine(String.format(Locale.US, "Power lost: %.1f W", r.watts));

        if (!r.encoder) {
            joinedTelemetry.addLine("No encoder signal, so no speed or coast time. Plug in its encoder cable to get them");
        } else if (Double.isNaN(r.coastSeconds)) {
            joinedTelemetry.addLine("No coast time: it stopped too fast or never stopped");
        } else {
            joinedTelemetry.addLine(String.format(Locale.US, "Coasts for: %.2f s, %s", r.coastSeconds,
                    r.coastShape < 0.75 ? "drag is about the same at every speed"
                            : r.coastShape < 0.85 ? "drag grows a bit with speed" : "drag grows with speed"));
            joinedTelemetry.addLine(compare(history, column + 1, "%.2f s", 0));
        }
        if (r.lowBattery) joinedTelemetry.addLine("LOW BATTERY: couldn't reach " + topVolts + " V, don't compare this run");
        joinedTelemetry.addLine();
    }

    // "last run 1.20 A (+18%), first run 1.05 A (+35%)", only using runs at the same voltage
    private static String compare(List<double[]> history, int column, String format, double noise) {
        double[] now = history.get(history.size() - 1);
        if (Double.isNaN(now[column])) return "  not compared or saved";
        double first = Double.NaN, last = Double.NaN;
        for (double[] run : history.subList(0, history.size() - 1)) {
            if (run[0] != now[0] || Double.isNaN(run[column])) continue;
            if (Double.isNaN(first)) first = run[column];
            last = run[column];
        }
        if (Double.isNaN(last)) return "  nothing to compare to yet";
        return "  last run " + change(last, now[column], format, noise)
                + ", first run " + change(first, now[column], format, noise);
    }

    private static String change(double before, double now, String format, double noise) {
        String percent = Math.abs(now - before) <= noise
                ? "same, within the noise" : String.format(Locale.US, "%+.0f%%", 100 * (now / before - 1));
        return String.format(Locale.US, format, before) + " (" + percent + ")";
    }

    // every run so far, 20 ms apart, so it graphs as a line in AdvantageScope with nothing else to open.
    // NaN = not measured, it has to be logged or that run would show the value of the one before
    private void logHistory(List<double[]> history) {
        for (int i = 0; i < history.size(); i++) {
            double[] run = history.get(i);
            log.number("ResistanceHistory/Run", i + 1);
            log.number("ResistanceHistory/TopVolts", run[0]);
            log.number("ResistanceHistory/IntakeAmps", run[1]);
            log.number("ResistanceHistory/IntakeCoastSeconds", run[2]);
            log.number("ResistanceHistory/TransferAmps", run[3]);
            log.number("ResistanceHistory/TransferCoastSeconds", run[4]);
            sleep(20);
        }
    }

    private void logIfMeasured(String name, double value) {
        if (!Double.isNaN(value)) log.number(name, value);
    }

    // rows without the date. a line that can't be read is skipped
    private static List<double[]> readHistory() {
        List<double[]> history = new ArrayList<>();
        if (!HISTORY.exists()) return history;
        try (BufferedReader in = new BufferedReader(new FileReader(HISTORY))) {
            String line;
            while ((line = in.readLine()) != null) {
                String[] parts = line.split(",");
                if (parts.length != HISTORY_COLUMNS || line.equals(HISTORY_HEADER)) continue;
                try {
                    double[] run = new double[HISTORY_COLUMNS - 1];
                    for (int i = 0; i < run.length; i++) run[i] = Double.parseDouble(parts[i + 1]);
                    history.add(run);
                } catch (NumberFormatException e) {
                    RobotLog.ww(TAG, "skipped a bad line in %s: %s", HISTORY, line);
                }
            }
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "couldn't read the history");
        }
        return history;
    }

    private static boolean saveHistory(double[] run) {
        boolean isNew = !HISTORY.exists();
        try (FileWriter out = new FileWriter(HISTORY, true)) {
            if (isNew) out.write(HISTORY_HEADER + "\n");
            StringBuilder line = new StringBuilder(new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date()));
            for (double value : run) line.append(String.format(Locale.US, ",%.4f", value)); // NaN writes as NaN
            out.write(line + "\n");
            return true;
        } catch (IOException e) {
            RobotLog.ee(TAG, e, "couldn't save the history");
            return false;
        }
    }

    private static double mean(List<Double> values) {
        double sum = 0;
        for (double v : values) sum += v;
        return sum / values.size();
    }

    // NaN for an empty list
    private static double median(List<Double> values) {
        if (values.isEmpty()) return Double.NaN;
        double[] sorted = new double[values.size()];
        for (int i = 0; i < sorted.length; i++) sorted[i] = values.get(i);
        Arrays.sort(sorted);
        int middle = sorted.length / 2;
        return sorted.length % 2 == 1 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
    }
}
