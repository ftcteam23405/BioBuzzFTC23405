package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.util.GoalAngleFilter;

import java.util.Locale;
import java.util.function.LongSupplier;

// two Axon Minis in position mode turn the turret. every angle in here is in turret deg from forward (0 = shooter
// facing forward, positive = left / ccw from above)
//
// 48T on the servos -> 20T on the encoder's shaft, 53T on the same shaft -> 97T on the turret
//
// the servos hold the position by themselves. the absolute encoder only measures: it says when the turret is there,
// where it was when a limelight frame was taken, and lets TurretServoTuner find the values marked "tuner"
@Configurable
@Config
public class Turret {

    // gears
    public static final double turretPerServo = 48.0 / 20 * 53 / 97; // turret turns per servo turn (1.31)
    public static final double encoderPerTurret = 97.0 / 53;         // encoder turns per turret turn (1.83)

    // servos. both turn the same way
    public static double servoRange = 350;         // tuner: deg the servos turn from position 0 to 1
    public static double servo1Forward = 0.5;      // tuner: servo positions when the shooter faces forward
    public static double servo2Forward = 0.5;
    public static boolean servosReversed = false;  // true if a higher position turns the turret right
    public static double lead = 0;                 // tuner: s the turret is behind its target while it moves. tracking
                                                   // aims this far ahead of the goal's motion

    // absolute encoder
    public static double minVoltage = 0, maxVoltage = 3.2; // lowest / highest voltage it reads over one of its turns
    public static double encoderForward = 232.7;   // tuner: reading (0-360 deg) when the shooter faces forward
    public static boolean encoderReversed = false; // tuner: true if the reading goes down as the turret turns left

    // half a turn each way. when the goal goes behind the robot the turret holds at +/-180 until the goal is wrapBuffer
    // past it, then swings a full turn to the other side. the buffer keeps it from swinging back and forth
    public static double minDegrees = -180, maxDegrees = 180;
    public static double wrapBuffer = 5;
    public static double wrapError = 90; // the testers don't count aim error above this (mid swing)
    public static double tolerance = 2;

    // aiming
    public static double pivotForward = -1.5, pivotLeft = 0;
    public static double cameraYawOffset = 0; // deg
    public static double maxCorrectionSpeed = 60; // deg/s, limelight ignored above this

    static LongSupplier clock = System::nanoTime;

    public static void setClockForTests(LongSupplier clock) {
        Turret.clock = clock;
    }

    private final ServoImplEx servo1, servo2;
    private final AnalogInput encoder;

    private boolean enabled = false;
    private boolean tracking = false;
    private double target = 0;
    private double targetRate = 0; // deg/s
    private boolean clamped = false;

    private double angle = 0, velocity = 0;
    private double voltage = 0, encoderDegrees = Double.NaN;
    private long closeSince = 0, offSince = 0;
    private boolean wrapped = false;
    private boolean positionsSet = false; // the tuner is setting the servo positions itself

    private final GoalAngleFilter angleFilter = new GoalAngleFilter();
    private double odometryAngle = 0;
    private double limelightAngle = Double.NaN;
    private double fusedAngle = Double.NaN; // deg, GoalAngleFilter output (FUSED aim source only)
    private Pose lastAimPose = null;
    private long lastAimNanos = 0;

    // a limelight frame is ~30-150 ms old by the time aim() gets it, so its tx has to be compared with where
    // the turret (and the robot) were when the image was taken, not where they are now. otherwise while the
    // turret turns the goal looks like it moved ahead of it, the target runs away and it jerks back and forth.
    // where it was then is estimated from its velocity: angle - velocity * how old the frame is
    private long positionNanos = 0;          // when angle / velocity were read
    private double latencyCompensation = 0;  // deg, turret now - turret when the last frame was taken

    // deg added to the goal angle after the filter (shoot on the move, see ShootOnTheMove). 0 = aim straight at the goal
    private double aimOffset = 0;
    private double aimOffsetRate = 0; // deg/s aimOffset is changing at, for lead
    private int wraps = 0; // times tracking has wrapped (swung a full turn at a limit)

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(ServoImplEx.class, "turretServo1"),
                hardwareMap.get(ServoImplEx.class, "turretServo2"),
                hardwareMap.get(AnalogInput.class, "encoder"));
    }

    public Turret(ServoImplEx servo1, ServoImplEx servo2, AnalogInput encoder) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.encoder = encoder;

        // the hub's default is only 600-2400 us, which would cut off both ends of the axon's range
        PwmControl.PwmRange full = new PwmControl.PwmRange(500, 2500);
        servo1.setPwmRange(full);
        servo2.setPwmRange(full);

        read();
        stop();
    }

    // servo position change for this many deg of turret
    public static double degreesToPosition(double degrees) {
        return (servosReversed ? -1 : 1) * degrees / turretPerServo / servoRange;
    }

    // deg the servos can turn the turret left (or right) before one of them is at position 0 or 1
    private static double reach(boolean left) {
        double room = left != servosReversed ? 1 - Math.max(servo1Forward, servo2Forward)
                : Math.min(servo1Forward, servo2Forward);
        return room * servoRange * turretPerServo;
    }

    // minDegrees / maxDegrees, or less if the servos can't reach that far
    public static double lowestAngle() {
        return Math.max(minDegrees, -reach(false));
    }

    public static double highestAngle() {
        return Math.min(maxDegrees, reach(true));
    }

    private void read() {
        voltage = encoder.getVoltage();
        double before = encoderDegrees;
        encoderDegrees = Range.clip((voltage - minVoltage) / Math.max(maxVoltage - minVoltage, 1e-3), 0, 1) * 360;

        long now = clock.getAsLong();
        double dt = (now - positionNanos) / 1e9;
        // the encoder repeats every 197 deg of turret. starts as the one closest to forward, then counts from there
        double moved = Double.isNaN(before) ? 0 : fromEncoder(encoderDegrees - before);
        if (Double.isNaN(before)) angle = fromEncoder(encoderDegrees - encoderForward);
        else angle += moved;
        // smoothed over ~50 ms, the voltage is noisy
        if (dt > 0 && dt < 0.5) velocity += (moved / dt - velocity) * dt / (dt + 0.05);
        else velocity = 0;
        positionNanos = now;
    }

    // encoder deg -> turret deg, the closest to 0 of the ones that fit (-98 to +98)
    private static double fromEncoder(double degrees) {
        return (encoderReversed ? -1 : 1) * GoalAngleFilter.wrap(degrees) / encoderPerTurret;
    }

    // the servos say which of the encoder's repeats is the right one: the one at the target, once it has stayed there.
    // if a servo was turned past the end of its range by hand (wrapped), it goes a full servo turn (472 deg) away from
    // the target instead. the encoder then shows 79 deg off, and the servos turn off so they can't pull on the wires
    private void compareToTarget(long now) {
        double off = fromEncoder(encoderDegrees - encoderForward - (encoderReversed ? -1 : 1) * target * encoderPerTurret);
        if (Math.abs(off) > 10) closeSince = now;
        else if ((now - closeSince) / 1e9 > 0.3) angle = target + off;

        double wrappedOff = Math.abs(fromEncoder(360 * turretPerServo * encoderPerTurret));
        if (Math.abs(Math.abs(off) - wrappedOff) > 8 || Math.abs(velocity) > 20) offSince = now;
        else if ((now - offSince) / 1e9 > 1) wrapped = true;
    }

    // only for the tuner: sets the servo positions directly. NaN = that servo off. any other command ends it
    public void setPositions(double position1, double position2) {
        tracking = false;
        enabled = false;
        positionsSet = true;
        sentPosition = Double.NaN;
        send(servo1, position1);
        send(servo2, position2);
    }

    private static void send(ServoImplEx servo, double position) {
        if (Double.isNaN(position)) servo.setPwmDisable();
        else servo.setPosition(Range.clip(position, 0, 1));
    }

    // ---------------- commands ----------------

    // hold an angle, stops tracking
    public void setTargetDegrees(double degrees) {
        tracking = false;
        targetRate = 0;
        enable();
        updateTarget(degrees);
    }

    public void startTracking() {
        if (!tracking) target = angle; // unwrap() starts from where the turret is
        tracking = true;
        enable();
    }

    private void enable() {
        if (!enabled) closeSince = offSince = clock.getAsLong();
        enabled = true;
        positionsSet = false;
    }

    // servos off, the turret turns freely if they're programmed to let go without a signal
    public void stop() {
        tracking = false;
        enabled = false;
        targetRate = 0;
        positionsSet = false;
        servosOff();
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

        // tx says where the goal was relative to the turret WHEN THE IMAGE WAS TAKEN, so add it to the turret
        // angle from then (it was read a loop ago, so back it up from that read), and shift by how much
        // the robot's motion has moved the goal since then. limelight-only doesn't trust pedro for the shift
        double measurement = Double.NaN;
        if (!Double.isNaN(limelightAngle)) {
            // not clamped at 0: the angle is from LAST loop's periodic(), so a frame taken after that read has a
            // negative age and the turret is extrapolated forward to it instead of using the stale angle
            double turretAge = (positionNanos - captureNanos) / 1e9;
            double turretThen = angle - velocity * turretAge;
            latencyCompensation = angle - turretThen;

            double frameAge = Math.max(0, (now - captureNanos) / 1e9);
            double motionRate = lastLoop ? motion / dt : 0; // deg/s the robot is moving the goal
            double shift = aimSource == AimSource.LIMELIGHT ? 0 : motionRate * frameAge;

            measurement = GoalAngleFilter.wrap(turretThen + cameraYawOffset - limelightAngle + shift);
            if (Math.abs(velocity) > maxCorrectionSpeed) measurement = Double.NaN;
            this.limelightAngle = measurement;
        }

        double before = target;
        switch (aimSource) {
            case ODOMETRY:
                // pedro only, the limelight is still read above but only for telemetry
                targetRate = lastLoop ? motion / dt + aimOffsetRate : 0;
                updateTarget(unwrap(odometryAngle + aimOffset));
                break;
            case LIMELIGHT:
                // limelight only: no lead (that comes from pedro), hold the last target between frames
                targetRate = 0;
                if (!Double.isNaN(measurement)) updateTarget(unwrap(measurement + aimOffset));
                break;
            default:
                targetRate = lastLoop ? motion / dt + aimOffsetRate : 0;
                fusedAngle = angleFilter.update(odometryAngle, measurement);
                updateTarget(unwrap(fusedAngle + aimOffset));
        }
        // a jump of more than half a turn in one loop is unwrap() switching sides at a limit
        if (Math.abs(target - before) > 180) wraps++;
    }

    // deg, added to the filtered goal angle before it's turned into a target. the filters still see the real goal,
    // so limelight corrections keep working. set it every loop before aim(), or 0 to turn it off
    public void setAimOffset(double degrees) {
        setAimOffset(degrees, 0);
    }

    // same, for an offset that keeps changing at degreesPerSecond
    public void setAimOffset(double degrees, double degreesPerSecond) {
        aimOffset = degrees;
        aimOffsetRate = degreesPerSecond;
    }

    public double getAimOffset() {
        return aimOffset;
    }

    // times tracking has wrapped (swung a full turn at a limit)
    public int getWraps() {
        return wraps;
    }

    public void resetWraps() {
        wraps = 0;
    }

    // which sources aim() uses. FUSED (pedro + limelight through GoalAngleFilter) is what matches use,
    // the other two are for the testers to check each source on its own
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

    // copy of the target closest to the last target, within the limits +/- wrapBuffer. stays on the same side
    // (held at the limit by updateTarget) until the goal is wrapBuffer past a limit, then wraps a full turn.
    // the buffer is so it can't flip back and forth when the goal is right behind the robot
    private double unwrap(double degrees) {
        double turn = 360, lowest = lowestAngle(), highest = highestAngle();
        double min = lowest - wrapBuffer, max = highest + wrapBuffer;
        double best = Double.NaN;
        for (double c = degrees + turn * Math.ceil((min - degrees) / turn); c <= max; c += turn) {
            if (Double.isNaN(best) || Math.abs(c - target) < Math.abs(best - target)) best = c;
        }
        if (!Double.isNaN(best)) return best;

        // limits less than a turn apart and the goal is in the gap between them: stay at the limit we're already
        // at. picking the limit nearest the goal would flip sides every time the goal crosses the middle of the gap
        return Math.abs(target - lowest) < Math.abs(target - highest) ? lowest : highest;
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
        read();

        if (enabled) compareToTarget(positionNanos);
        if (positionsSet) return;
        if (enabled && !wrapped) sendTarget();
        else servosOff();
    }

    private void updateTarget(double degrees) {
        double clipped = Range.clip(degrees, lowestAngle(), highestAngle());
        clamped = clipped != degrees;
        if (Math.abs(clipped - target) > 10) closeSince = positionNanos; // it still has to get there
        target = clipped;
    }

    private double sentPosition = Double.NaN; // servo 1's, NaN = servos off

    private void sendTarget() {
        double move = degreesToPosition(Range.clip(target + targetRate * lead, lowestAngle(), highestAngle()));
        // each write is a hub command, and the axon ignores changes under 2 us (0.001) anyway
        if (Math.abs(servo1Forward + move - sentPosition) < 0.0003) return; // false while sentPosition is NaN
        sentPosition = servo1Forward + move;
        send(servo1, servo1Forward + move);
        send(servo2, servo2Forward + move);
    }

    // no signal. setPosition turns it back on
    private void servosOff() {
        sentPosition = Double.NaN;
        servo1.setPwmDisable();
        servo2.setPwmDisable();
    }

    public boolean isWrapped() {
        return wrapped;
    }

    // why the turret is off and what to do, null if nothing is wrong. show it on the driver station
    public String getWarning() {
        if (!wrapped) return null;
        return String.format(Locale.US, "TURRET OFF: it stopped %.0f deg from its target, so it was probably turned past "
                + "the servos' range. Turn it back the way it came, to forward, and start the opmode again.",
                Math.abs(fromEncoder(360 * turretPerServo * encoderPerTurret)));
    }

    // absolute encoder
    public double getVoltage() {
        return voltage;
    }

    // abs encoder reading 0-360 deg
    public double getEncoderDegrees() {
        return encoderDegrees;
    }

    // turret deg from forward, measured by the encoder. can be 197 deg off until the servos have been on for a moment
    public double getAngle() {
        return angle;
    }

    // deg/s
    public double getVelocity() {
        return velocity;
    }

    public double getTargetDegrees() {
        return target;
    }

    // deg
    public double getError() {
        return target - angle;
    }

    public boolean isClamped() {
        return clamped;
    }

    public boolean atTarget() {
        return enabled && !wrapped && !clamped && Math.abs(getError()) < tolerance;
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

    // deg, pedro + limelight through GoalAngleFilter. NaN until aim() runs with the FUSED source
    public double getFusedAngle() {
        return fusedAngle;
    }

    // deg
    public double getOdometryAngle() {
        return odometryAngle;
    }

    // deg
    public double getLimelightAngle() {
        return limelightAngle;
    }

    // deg the turret moved between the last limelight image being taken and aim() using it. this is how far
    // off the goal angle would have been without the latency compensation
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

    public CommandBuilder toTargetDegrees(double degrees) {
        return Commands.instant(() -> setTargetDegrees(degrees));
    }

    public CommandBuilder center() {
        return toTargetDegrees(0);
    }

    public CommandBuilder off() {
        return Commands.instant(this::stop);
    }

    public CommandBuilder waitUntilAtTarget() {
        return Commands.waitUntil(this::atTarget);
    }
}
