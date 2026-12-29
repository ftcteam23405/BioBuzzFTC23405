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
import org.firstinspires.ftc.teamcode.commandbase.util.ServoWrapCheck;

import java.util.function.LongSupplier;

// two Axon Minis in position mode turn the turret. every angle in here is in turret deg from forward (0 = shooter
// facing forward, positive = left / ccw from above)
//
// 48T on the servos -> 20T on the encoder's shaft, 53T on the same shaft -> 97T on the turret
//
// the servos only know where they are within one turn. if the turret gets turned past that, they'd drive it a full
// servo turn (472 deg of turret) the wrong way. ServoWrapCheck notices from the feedback wire + the encoder, and the
// servos stay off until the turret is turned back by hand. forward doesn't have to be set again after that, only if a
// gear, a servo horn or the encoder comes off or slips (TurretTester does it)
@Configurable
@Config
public class Turret {

    // gears
    public static final double turretPerServo = 48.0 / 20 * 53 / 97; // turret turns per servo turn (1.31)
    public static final double encoderPerTurret = 97.0 / 53;         // encoder turns per turret turn (1.83)

    // servos
    public static double servoRange = 350;         // deg the servo turns from position 0 to 1 (axon mini: 350 max)
    public static boolean servo1Reversed = false;  // true if a higher position turns the turret right
    public static boolean servo2Reversed = false;
    public static double servo1Forward = 0.5;      // servo position when the shooter faces forward
    public static double servo2Forward = 0.5;

    // servo 1's feedback wire (its position, 0-360 deg)
    public static double minFeedbackVoltage = 0, maxFeedbackVoltage = 3.3;
    public static boolean feedbackReversed = false; // true if the reading goes down as the turret turns left
    public static double feedbackForward = -1;      // reading (deg) when the shooter faces forward. -1 = not set yet,
                                                    // the turret won't move until TurretTester has set it

    // absolute encoder
    public static double minVoltage = 0, maxVoltage = 3.2; // lowest / highest voltage it reads over one of its turns
    public static boolean encoderReversed = false;  // true if the reading goes down as the turret turns left
    public static double encoderForward = 232.7;    // reading (deg) when the shooter faces forward

    // 416 deg of turning, so there are two ways to face most of the back. tracking stays on the side it's on until the
    // goal is wrapBuffer past the limit, then swings a full turn to the other side
    public static double minDegrees = -208, maxDegrees = 208;
    public static double wrapBuffer = 5;
    public static double wrapError = 90; // the testers don't count aim error above this (mid swing)
    public static double tolerance = 2;

    // aiming
    public static double pivotForward = -1.5, pivotLeft = 0;
    public static double cameraYawOffset = 0; // deg
    public static double maxCorrectionSpeed = 60; // deg/s, limelight ignored above this

    static LongSupplier clock = System::nanoTime;

    private final ServoImplEx servo1, servo2;
    private final AnalogInput feedback, encoder;
    private final ServoWrapCheck check = new ServoWrapCheck();

    private boolean enabled = false;
    private boolean tracking = false;
    private double target = 0;
    private boolean clamped = false;

    private double angle = 0, velocity = 0;
    private double feedbackVoltage = 0, feedbackDegrees = 0, voltage = 0, encoderDegrees = 0;

    private int movingServo = 0;           // 1 or 2 = TurretTester is moving only that servo to set forward
    private double movingServoPosition = 0;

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

    // deg added to the goal angle after the filter (shoot on the move, see SOTMTest). 0 = aim straight at the goal
    private double aimOffset = 0;
    private int wraps = 0; // times tracking has wrapped (swung a full turn at a limit)

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.get(ServoImplEx.class, "turretServo1"),
                hardwareMap.get(ServoImplEx.class, "turretServo2"),
                hardwareMap.get(AnalogInput.class, "turretFeedback"), // servo 1's feedback wire
                hardwareMap.get(AnalogInput.class, "encoder"));
    }

    Turret(ServoImplEx servo1, ServoImplEx servo2, AnalogInput feedback, AnalogInput encoder) {
        this.servo1 = servo1;
        this.servo2 = servo2;
        this.feedback = feedback;
        this.encoder = encoder;

        // the hub's default is only 600-2400 us, which would cut off both ends of the axon's range
        PwmControl.PwmRange full = new PwmControl.PwmRange(500, 2500);
        servo1.setPwmRange(full);
        servo2.setPwmRange(full);

        read();
        stop();
    }

    // servo position that puts the turret at this angle
    static double servo1Position(double degrees) {
        return servo1Forward + (servo1Reversed ? -1 : 1) * degrees / turretPerServo / servoRange;
    }

    static double servo2Position(double degrees) {
        return servo2Forward + (servo2Reversed ? -1 : 1) * degrees / turretPerServo / servoRange;
    }

    // deg the servos can turn the turret left (or right) before one of them is at position 0 or 1
    private static double reach(boolean left) {
        double one = left != servo1Reversed ? 1 - servo1Forward : servo1Forward;
        double two = left != servo2Reversed ? 1 - servo2Forward : servo2Forward;
        return Math.min(one, two) * servoRange * turretPerServo;
    }

    // minDegrees / maxDegrees, or less if the servos can't reach that far
    public static double lowestAngle() {
        return Math.max(minDegrees, -reach(false));
    }

    public static double highestAngle() {
        return Math.min(maxDegrees, reach(true));
    }

    private static double toDegrees(double volts, double min, double max) {
        return Range.clip((volts - min) / Math.max(max - min, 1e-3), 0, 1) * 360;
    }

    private void read() {
        feedbackVoltage = feedback.getVoltage();
        feedbackDegrees = toDegrees(feedbackVoltage, minFeedbackVoltage, maxFeedbackVoltage);
        voltage = encoder.getVoltage();
        encoderDegrees = toDegrees(voltage, minVoltage, maxVoltage);

        long now = clock.getAsLong();
        double before = angle, dt = (now - positionNanos) / 1e9;
        check.update(feedbackDegrees, encoderDegrees, now);
        angle = check.getAngle();
        // smoothed over ~50 ms, the voltage is noisy
        if (dt > 0 && dt < 0.5) velocity += ((angle - before) / dt - velocity) * dt / (dt + 0.05);
        else velocity = 0;
        positionNanos = now;
    }

    // ---------------- setting forward (TurretTester only) ----------------

    // moves one servo to a position with the other one off. skips the wrap check, because that needs forward to be set
    public void moveOneServo(int servo, double position) {
        tracking = false;
        enabled = false;
        sentTarget = Double.NaN;
        movingServo = servo;
        movingServoPosition = Range.clip(position, 0, 1);
    }

    public int getMovingServo() {
        return movingServo;
    }

    public double getMovingServoPosition() {
        return movingServoPosition;
    }

    // position servo 1 should already be at, so starting to move it doesn't make it jump. only an estimate: it takes
    // position 0.5 to be the middle of the feedback
    public double estimateServo1Position() {
        double direction = servo1Reversed == feedbackReversed ? 1 : -1;
        return Range.clip(0.5 + direction * (feedbackDegrees - 180) / servoRange, 0, 1);
    }

    // the shooter faces forward right now, held there by the one servo that's on
    public void saveForward() {
        if (movingServo == 2) {
            servo2Forward = movingServoPosition;
        } else if (movingServo == 1) {
            servo1Forward = movingServoPosition;
            feedbackForward = feedbackDegrees;
            encoderForward = encoderDegrees;
        }
    }

    // ---------------- commands ----------------

    // hold an angle, stops tracking
    public void setTargetDegrees(double degrees) {
        tracking = false;
        enabled = true;
        movingServo = 0;
        updateTarget(degrees);
    }

    public void startTracking() {
        if (!tracking) target = angle; // unwrap() starts from where the turret is
        tracking = true;
        enabled = true;
        movingServo = 0;
    }

    // servos off, the turret turns freely if they're programmed to let go without a signal
    public void stop() {
        tracking = false;
        enabled = false;
        movingServo = 0;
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
                updateTarget(unwrap(odometryAngle + aimOffset));
                break;
            case LIMELIGHT:
                // limelight only: hold the last target between frames
                if (!Double.isNaN(measurement)) updateTarget(unwrap(measurement + aimOffset));
                break;
            default:
                fusedAngle = angleFilter.update(odometryAngle, measurement);
                updateTarget(unwrap(fusedAngle + aimOffset));
        }
        // a jump of more than half a turn in one loop is unwrap() switching sides at a limit
        if (Math.abs(target - before) > 180) wraps++;
    }

    // deg, added to the filtered goal angle before it's turned into a target. the filters still see the real goal,
    // so limelight corrections keep working. set it every loop before aim(), or 0 to turn it off
    public void setAimOffset(double degrees) {
        aimOffset = degrees;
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

        if (movingServo == 1) {
            servo2.setPwmDisable();
            servo1.setPosition(movingServoPosition);
        } else if (movingServo == 2) {
            servo1.setPwmDisable();
            servo2.setPosition(movingServoPosition);
        } else if (enabled && check.getState() == ServoWrapCheck.State.OK) {
            sendTarget();
        } else {
            servosOff();
        }
    }

    private void updateTarget(double degrees) {
        double clipped = Range.clip(degrees, lowestAngle(), highestAngle());
        clamped = clipped != degrees;
        target = clipped;
    }

    // deg, target changes smaller than this aren't sent (each write is a hub command). the axon ignores anything
    // under 2 us = 0.46 deg of turret anyway
    public static double targetDeadband = 0.1;
    private double sentTarget = Double.NaN; // NaN = servos off

    private void sendTarget() {
        if (Math.abs(target - sentTarget) < targetDeadband) return; // false while sentTarget is NaN
        sentTarget = target;
        servo1.setPosition(Range.clip(servo1Position(target), 0, 1));
        servo2.setPosition(Range.clip(servo2Position(target), 0, 1));
    }

    // no signal. setPosition turns it back on
    private void servosOff() {
        sentTarget = Double.NaN;
        servo1.setPwmDisable();
        servo2.setPwmDisable();
    }

    public ServoWrapCheck.State getCheckState() {
        return check.getState();
    }

    // why the turret isn't moving and what to do, null if nothing is wrong. show it on the driver station
    public String getWarning() {
        return check.getWarning();
    }

    // encoder deg the servo feedback and the encoder disagree by, should stay near 0 everywhere
    public double getMismatch() {
        return check.getMismatch();
    }

    public double getFeedbackVoltage() {
        return feedbackVoltage;
    }

    // servo 1's feedback, 0-360 deg
    public double getFeedbackDegrees() {
        return feedbackDegrees;
    }

    // absolute encoder
    public double getVoltage() {
        return voltage;
    }

    // abs encoder reading 0-360 deg
    public double getEncoderDegrees() {
        return encoderDegrees;
    }

    // turret deg from forward, from the encoder and the servo feedback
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
        return enabled && check.getState() == ServoWrapCheck.State.OK && !clamped && Math.abs(getError()) < tolerance;
    }

    // call after follower.setPose() or a heading reset
    public void resetFilter() {
        angleFilter.reset();
        odometryAngle = 0;
        limelightAngle = Double.NaN;
        fusedAngle = Double.NaN;
        lastAimPose = null;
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
