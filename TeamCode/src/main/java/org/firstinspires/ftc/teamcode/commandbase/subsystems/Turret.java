package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.util.GoalAngleFilter;

import java.util.function.LongSupplier;

// turret driven by TWO positional servos on the same gear. everything outside this class is in TURRET DEGREES
// from forward (0 = shooter facing forward, + = left / ccw from above). inside, an angle is turned into a
// servo 1 position with angleToPos(), and servo 2 gets servo2Pos() of that so the two never fight.
//
// set up in this order (each tuner explains itself at the top of its file):
// 1. TurretSyncTuner  -> servo2Mirrored, servo2Offset   (both servos agree, no fighting / buzzing)
// 2. TurretZeroTuner  -> forwardPos, reversed            (servo 1 pos where the shooter faces forward)
// 3. TurretTuner      -> servoRange/gearRatio check, leadTime, watch it wrap
//
// WRAP: tracking uses the whole servo travel (servo 1 pos 0..1, or minPos..maxPos). the turret stays on the side
// it's on until it hits pos 0 or 1, then swings a full turn to the same heading from the other side.


// atTarget() means the servos have been sent the target. the limelight aim uses the angle that was COMMANDED
// when the frame was taken (from a short history), not a guess of where the turret was.
// getPredictedAngle() is a PREDICTION, not a measurement: the servos have no feedback, so it just moves toward
// the command at servoSpeed. telemetry only, nothing in the aiming uses it
@Configurable
@Config
public class Turret {


    public static double pwmLow = 500, pwmHigh = 2500; //axon and gobilda servos use full 500-2500

    // geometry
    public static double servoRange = 355;

    public static double gearRatio = 1 / 1.51;
    public static boolean reversed = false; // true if a higher servo 1 pos turns the turret RIGHT (clockwise)

    // calibration
    public static double forwardPos = 0.5;        // servo 1 pos with the shooter facing forward (TurretZeroTuner)
    public static boolean servo2Mirrored = false;  // servos face each other: servo 2 = 1 - servo 1 + offset
    public static double servo2Offset = 0;        // servo 2 trim so it matches servo 1 (TurretSyncTuner)

    // limits and wrap, all servo 1 positions
    public static double minPos = 0, maxPos = 1; // soft limits AND the wrap points. keep inside any hard stop
    public static double wrapBuffer = 0;         // deg the goal can go past pos 0 / 1 (turret holds there) before it wraps

    // motion
    public static double servoSpeed = 400; // turret deg/s, only for the getPredictedAngle() telemetry prediction
    public static double leadTime = 0;     // s, aims ahead by targetRate * leadTime while tracking (servo lag)
    public static double settleTolerance = 2; // deg, atTarget() once the predicted angle is this close to the command

    // aiming
    public static double pivotForward = -1.5, pivotLeft = 0;
    public static double cameraYawOffset = 0;     // deg
    public static double maxCorrectionSpeed = 60; // deg/s, limelight ignored while the command moves faster

    static LongSupplier clock = System::nanoTime;

    private final ServoImplEx servo1, servo2;

    private boolean enabled = false;   // servos are being driven
    private boolean tracking = false;
    private boolean powered1 = true, powered2 = true; // for TurretSyncTuner, both on otherwise
    private double rawPos = Double.NaN; // not NaN = drive servo 1 straight to this pos (tuners)

    private double target = 0;      // deg
    private double targetRate = 0;  // deg/s
    private double command = 0;     // deg actually sent (target + lead, clipped)
    private boolean clamped = false;

    private double predictedAngle = 0, predictedVelocity = 0; // deg, deg/s, PREDICTED from the commands (no servo feedback)
    private double pos1 = Double.NaN, pos2 = Double.NaN; // last pos written to each servo
    private double servoPos = Double.NaN; // servo 1 pos for the current command, updated every periodic()
    private int wraps = 0;                // times tracking has wrapped at pos 0 / 1
    private long lastPeriodicNanos = 0;

    private final GoalAngleFilter angleFilter = new GoalAngleFilter();
    private double odometryAngle = 0;
    private double limelightAngle = Double.NaN;
    private double fusedAngle = Double.NaN;
    private Pose lastAimPose = null;
    private long lastAimNanos = 0;

    // a limelight frame is ~30-150 ms old by the time aim() gets it, so its tx has to be compared with where
    // the turret was pointed when the image was taken. that's looked up in the last HISTORY commands
    private static final int HISTORY = 64; // ~0.5-1 s of loops
    private final long[] historyNanos = new long[HISTORY];
    private final double[] historyCommand = new double[HISTORY];
    private int historyCount = 0, historyHead = 0;
    private double commandRate = 0; // deg/s
    private double latencyCompensation = 0;

    // deg added to the goal angle after the filter (shoot on the move, see SOTMTest). 0 = aim straight at the goal
    private double aimOffset = 0;

    public Turret(HardwareMap hardwareMap) {
        servo1 = hardwareMap.get(ServoImplEx.class, "turret1");
        servo2 = hardwareMap.get(ServoImplEx.class, "turret2");
        applyPwmRange();
        // nothing is written until the first command, so init doesn't move the turret
    }

    public void applyPwmRange() {
        PwmControl.PwmRange range = new PwmControl.PwmRange(pwmLow, pwmHigh);
        servo1.setPwmRange(range);
        servo2.setPwmRange(range);
    }



    // turret deg per 1.0 of servo pos
    public static double degreesPerPos() {
        return servoRange / gearRatio;
    }

    private static double dir() {
        return reversed ? -1 : 1;
    }

    public static double posToAngle(double pos) {
        return dir() * (pos - forwardPos) * degreesPerPos();
    }

    public static double angleToPos(double angle) {
        return forwardPos + dir() * angle / degreesPerPos();
    }

    // servo 2 pos for a servo 1 pos
    public static double servo2Pos(double servo1Pos) {
        return servo2Mirrored ? 1 - servo1Pos + servo2Offset : servo1Pos + servo2Offset;
    }

    // servo 1 pos limits: minPos / maxPos, and also wherever servo 2 would go past 0 or 1
    public static double lowPos() {
        return Math.max(Math.max(minPos, 0), servo2Mirrored ? servo2Offset : -servo2Offset);
    }

    public static double highPos() {
        return Math.min(Math.min(maxPos, 1), servo2Mirrored ? 1 + servo2Offset : 1 - servo2Offset);
    }

    // deg, the whole range the servos can put the turret in
    public static double minAngle() {
        return Math.min(posToAngle(lowPos()), posToAngle(highPos()));
    }

    public static double maxAngle() {
        return Math.max(posToAngle(lowPos()), posToAngle(highPos()));
    }

    // deg of heading both wrap sides can reach (servo range - 360). this is the hysteresis that stops it flipping
    // back and forth. negative = the servos can't do a full turn, that many deg is a dead zone it waits at a limit for
    public static double wrapOverlap() {
        return maxAngle() - minAngle() - 360;
    }



    // hold an angle in deg, stops tracking. clipped to the servo range
    public void setTarget(double degrees) {
        tracking = false;
        targetRate = 0;
        rawPos = Double.NaN;
        enable();
        updateTarget(degrees, minAngle(), maxAngle());
    }

    public void setTargetDegrees(double degrees) {
        setTarget(degrees);
    }

    public void startTracking() {
        if (!tracking && !enabled) target = predictedAngle; // unwrap() starts from where the turret is
        tracking = true;
        rawPos = Double.NaN;
        enable();
    }

    // TUNERS: drive servo 1 straight to a pos (servo 2 follows through servo2Pos), no angle mapping or limits
    // other than 0..1, so forwardPos can be changed live without the turret jumping
    public void setServoPos(double pos) {
        tracking = false;
        targetRate = 0;
        rawPos = Range.clip(pos, 0, 1);
        enable();
    }

    public boolean isRawPos() {
        return !Double.isNaN(rawPos);
    }

    // TUNERS: power each servo on its own (off = limp). both on for everything else
    public void setPowered(boolean servo1On, boolean servo2On) {
        if (!servo1On && powered1) disable(servo1, 1);
        if (!servo2On && powered2) disable(servo2, 2);
        powered1 = servo1On;
        powered2 = servo2On;
    }

    // stop tracking and hold where it's pointing now
    public void stop() {
        if (!enabled) return;
        tracking = false;
        targetRate = 0;
        if (isRawPos()) return;
        updateTarget(command, minAngle(), maxAngle());
    }

    // servos off, the turret turns freely by hand. the predicted angle stays where it was
    public void relax() {
        tracking = false;
        enabled = false;
        targetRate = 0;
        rawPos = Double.NaN;
        disable(servo1, 1);
        disable(servo2, 2);
    }

    private void enable() {
        enabled = true;
    }

    private void disable(ServoImplEx servo, int which) {
        servo.setPwmDisable();
        if (which == 1) pos1 = Double.NaN;
        else pos2 = Double.NaN;
    }

    public boolean isTracking() {
        return tracking;
    }

    public boolean isEnabled() {
        return enabled;
    }

    // call every loop while tracking, before periodic()
    public void aim(Pose robot, double limelightAngle) {
        aim(robot, Shooter.closestGoal(robot), limelightAngle);
    }

    // no capture time: treats the frame as taken right now, so no latency compensation
    public void aim(Pose robot, Pose goal, double limelightAngle) {
        aim(robot, goal, limelightAngle, clock.getAsLong());
    }

    // captureNanos = System.nanoTime() when the limelight image was taken (Limelight.getFrameCaptureNanos())
    public void aim(Pose robot, Pose goal, double limelightAngle, long captureNanos) {
        if (!tracking) return;

        odometryAngle = angleTo(robot, goal);

        long now = clock.getAsLong();
        double dt = (now - lastAimNanos) / 1e9;
        boolean lastLoop = lastAimPose != null && dt > 0 && dt <= 0.5;
        double motion = lastLoop ? GoalAngleFilter.wrap(odometryAngle - angleTo(lastAimPose, goal)) : 0;
        lastAimPose = robot;
        lastAimNanos = now;

        double measurement = Double.NaN;
        if (!Double.isNaN(limelightAngle)) {
            double turretThen = commandAt(captureNanos);
            latencyCompensation = command - turretThen;

            double frameAge = Math.max(0, (now - captureNanos) / 1e9);
            double motionRate = lastLoop ? motion / dt : 0;
            double shift = aimSource == AimSource.LIMELIGHT ? 0 : motionRate * frameAge;

            measurement = GoalAngleFilter.wrap(turretThen + cameraYawOffset - limelightAngle + shift);
            if (Math.abs(commandRate) > maxCorrectionSpeed) measurement = Double.NaN;
            this.limelightAngle = measurement;
        }

        double low = minAngle(), high = maxAngle();
        double before = target;
        switch (aimSource) {
            case ODOMETRY:
                targetRate = lastLoop ? motion / dt : 0;
                updateTarget(unwrap(odometryAngle + aimOffset), low, high);
                break;
            case LIMELIGHT:
                targetRate = 0;
                if (!Double.isNaN(measurement)) updateTarget(unwrap(measurement + aimOffset), low, high);
                break;
            default:
                targetRate = lastLoop ? motion / dt : 0;
                fusedAngle = angleFilter.update(odometryAngle, measurement);
                updateTarget(unwrap(fusedAngle + aimOffset), low, high);
        }
        // a jump of more than half a turn in one loop is unwrap() switching sides at pos 0 / 1
        if (Math.abs(target - before) > 180) wraps++;
    }

    // deg, added to the filtered goal angle before it's sent. the filters still see the real goal, so limelight
    // corrections keep working. set it every loop before aim(), or 0 to turn it off
    public void setAimOffset(double degrees) {
        aimOffset = degrees;
    }

    public double getAimOffset() {
        return aimOffset;
    }

    public enum AimSource { FUSED, LIMELIGHT, ODOMETRY }

    private AimSource aimSource = AimSource.FUSED;

    public void setAimSource(AimSource source) {
        if (source == aimSource) return;
        aimSource = source;
        resetFilter();
    }

    public AimSource getAimSource() {
        return aimSource;
    }

    // copy of a goal angle (+/- full turns) that tracking should go to: the one inside the servo range (pos 0..1)
    // closest to the current target. so it stays on the side it's on until the goal goes past pos 0 or 1
    // (+ wrapBuffer), then swings a full turn once. the caller clips it back to minAngle..maxAngle
    public double unwrap(double degrees) {
        return unwrap(degrees, target);
    }

    public static double unwrap(double degrees, double from) {
        double min = minAngle() - wrapBuffer, max = maxAngle() + wrapBuffer;
        double best = Double.NaN;
        for (double c = degrees + 360 * Math.ceil((min - degrees) / 360); c <= max; c += 360) {
            if (Double.isNaN(best) || Math.abs(c - from) < Math.abs(best - from)) best = c;
        }
        if (!Double.isNaN(best)) return best;

        // goal is in the dead zone the servos can't reach: stay at the limit we're already at
        return Math.abs(from - min) < Math.abs(from - max) ? min : max;
    }

    // deg, robot frame
    public static double angleTo(Pose robot, Pose goal) {
        double heading = robot.heading();
        double pivotX = robot.x() + pivotForward * Math.cos(heading) - pivotLeft * Math.sin(heading);
        double pivotY = robot.y() + pivotForward * Math.sin(heading) + pivotLeft * Math.cos(heading);

        double fieldAngle = Math.atan2(goal.y() - pivotY, goal.x() - pivotX);
        return GoalAngleFilter.wrap(Math.toDegrees(fieldAngle - heading));
    }

    public void periodic() {
        long now = clock.getAsLong();
        double dt = lastPeriodicNanos == 0 ? 0 : Math.min((now - lastPeriodicNanos) / 1e9, 0.1);
        lastPeriodicNanos = now;

        if (!enabled) {
            predictedVelocity = 0;
            commandRate = 0;
            return;
        }
        double lastCommand = command;

        double p;
        if (isRawPos()) {
            p = rawPos;
            command = posToAngle(p);
        } else {
            double lead = tracking ? leadTime * targetRate : 0;
            command = Range.clip(target + lead, minAngle(), maxAngle());
            p = angleToPos(command);
        }

        commandRate = dt > 0 ? (command - lastCommand) / dt : 0;
        record(now, command);

        // prediction only (telemetry): assume the servos move toward the command at servoSpeed
        double step = servoSpeed * dt;
        double move = Range.clip(command - predictedAngle, -step, step);
        predictedAngle += move;
        predictedVelocity = dt > 0 ? move / dt : 0;

        servoPos = Range.clip(p, 0, 1);
        write(p);
    }

    private void write(double p) {
        double p1 = Range.clip(p, 0, 1), p2 = Range.clip(servo2Pos(p), 0, 1);
        if (powered1 && (Double.isNaN(pos1) || Math.abs(p1 - pos1) > 1e-5)) {
            if (Double.isNaN(pos1)) servo1.setPwmEnable();
            servo1.setPosition(p1);
            pos1 = p1;
        }
        if (powered2 && (Double.isNaN(pos2) || Math.abs(p2 - pos2) > 1e-5)) {
            if (Double.isNaN(pos2)) servo2.setPwmEnable();
            servo2.setPosition(p2);
            pos2 = p2;
        }
    }

    private void record(long nanos, double degrees) {
        historyNanos[historyHead] = nanos;
        historyCommand[historyHead] = degrees;
        historyHead = (historyHead + 1) % HISTORY;
        historyCount = Math.min(historyCount + 1, HISTORY);
    }

    // deg commanded at that time: the newest command sent at or before it (the oldest one if it's older
    // than the whole history, the current one if nothing's been sent yet)
    private double commandAt(long nanos) {
        double result = command;
        for (int i = 1; i <= historyCount; i++) {
            int idx = (historyHead - i + HISTORY) % HISTORY;
            result = historyCommand[idx];
            if (historyNanos[idx] <= nanos) break;
        }
        return result;
    }

    private void updateTarget(double degrees, double min, double max) {
        double clipped = Range.clip(degrees, min, max);
        clamped = clipped != degrees;
        target = clipped;
    }

    // tells the prediction where the turret really is (e.g. 0 after pointing it forward by hand)
    public void setPrediction(double degrees) {
        predictedAngle = degrees;
        predictedVelocity = 0;
    }

    // ---------------- getters ----------------

    // deg from forward, PREDICTED from the commands and servoSpeed (not measured). telemetry only
    public double getPredictedAngle() {
        return predictedAngle;
    }

    // deg/s, predicted (telemetry only)
    public double getPredictedVelocity() {
        return predictedVelocity;
    }

    // deg/s the command is moving at
    public double getCommandRate() {
        return commandRate;
    }

    // deg
    public double getTarget() {
        return target;
    }

    public double getTargetDegrees() {
        return target;
    }

    // deg actually sent to the servos (target + lead, clipped)
    public double getCommand() {
        return command;
    }

    // deg, target - predicted angle (telemetry only)
    public double getPredictedError() {
        return target - predictedAngle;
    }

    // last pos written to each servo, NaN if it's unpowered / nothing written yet
    public double getServo1Pos() {
        return pos1;
    }

    public double getServo2Pos() {
        return pos2;
    }

    // servo 1 pos the turret is commanded to right now (0..1). updates every loop, including right after a wrap.
    // NaN until the first command
    public double getServoPos() {
        return servoPos;
    }

    // times tracking has wrapped (swung a full turn at pos 0 / 1)
    public int getWraps() {
        return wraps;
    }

    public void resetWraps() {
        wraps = 0;
    }

    // deg/s
    public double getTargetRate() {
        return targetRate;
    }

    public boolean isClamped() {
        return clamped;
    }

    // on target once the target isn't cut off by a limit AND the predicted angle has caught up to the command.
    // the servos have no feedback, so "caught up" comes from servoSpeed: tune it in TurretTuner ANGLE mode
    // (if this goes true before the turret really stops, lower servoSpeed)
    public boolean atTarget() {
        return enabled && !isRawPos() && !clamped && Math.abs(command - predictedAngle) < settleTolerance;
    }

    // call after follower.setPose() or a heading reset
    public void resetFilter() {
        angleFilter.reset();
        odometryAngle = 0;
        limelightAngle = Double.NaN;
        fusedAngle = Double.NaN;
        lastAimPose = null;
        targetRate = 0;
    }

    public double getFusedAngle() {
        return fusedAngle;
    }

    public double getOdometryAngle() {
        return odometryAngle;
    }

    public double getLimelightAngle() {
        return limelightAngle;
    }

    // deg the command moved between the last limelight image being taken and aim() using it
    public double getLatencyCompensation() {
        return latencyCompensation;
    }

    public double getFilterDx() {
        return angleFilter.getDx();
    }

    public int getFilterRejects() {
        return angleFilter.getRejects();
    }

    public int getFilterCorrections() {
        return angleFilter.getCorrections();
    }

    public CommandBuilder track() {
        return Commands.instant(this::startTracking);
    }

    public CommandBuilder toTarget(double degrees) {
        return Commands.instant(() -> setTarget(degrees));
    }

    public CommandBuilder toTargetDegrees(double degrees) {
        return toTarget(degrees);
    }

    public CommandBuilder center() {
        return toTarget(0);
    }

    public CommandBuilder off() {
        return Commands.instant(this::stop);
    }

    public CommandBuilder waitUntilAtTarget() {
        return Commands.waitUntil(this::atTarget);
    }
}
