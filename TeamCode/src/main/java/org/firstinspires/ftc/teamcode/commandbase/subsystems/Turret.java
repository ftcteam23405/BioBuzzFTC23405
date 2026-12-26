package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commandbase.util.GoalAngleFilter;
import org.firstinspires.ftc.teamcode.commandbase.util.SavedAngle;

import java.io.File;
import java.util.function.LongSupplier;

// every position, target, limit and PID number in here is in MOTOR ENCODER TICKS from forward
// (0 = shooter facing forward, positive = left / ccw from above). 145.1 * 97 / 53 = 265.6 ticks per turret turn,
// ~0.74 ticks per deg. degrees only show up in the aiming math and get turned into ticks with degreesToTicks()
//
// the analog absolute encoder is ONLY used to find where the turret is when the code starts (resync()).
// after that everything runs off the motor's own encoder, which the hub keeps counting between opmodes,
// so the zero is static and carries over from auto to teleop
@Configurable
@Config
public class Turret {

    // motor encoder (all the control math)
    public static double motorTicksPerRev = 145.1; // goBILDA 1150 rpm yellow jacket, at the output shaft
    public static double gearRatio = (double) 97 / 53;            // motor output turns per turret turn
    public static boolean motorReversed = true;   // flips power AND the encoder together, so the PID can't fight itself

    // absolute encoder (only for the starting position)
    public static double minVoltage = 0, maxVoltage = 3.2; // lowest / highest voltage it reads over one of its turns
    public static boolean encoderReversed = false;
    public static double encoderOffset = 231.3;    // abs encoder reading (0-360 deg) when the shooter faces forward
    public static double encoderGearRatio = gearRatio; // abs encoder turns per turret turn (same as the motor, 1 = on the turret)

    // -180 to +180 deg (half a turret turn each way). when the goal goes behind the robot the turret holds at
    // +/-180 until the goal is wrapBuffer past it, then swings a full turn to the other side
    public static double minTicks = -132.8, maxTicks = 132.8;
    public static double wrapBuffer = 3.7; // ticks (~5 deg) the goal can go past a limit before the turret wraps
    // deg, top of the window the abs encoder is trusted in at startup (see getAbsoluteAngle()). the window is
    // 360 / encoderGearRatio wide (~197 deg at 97/53), so by default -98 to +98 deg: start with the shooter
    // forward or turned up to 98 deg either way. only matters until an angle has been saved, see resync()
    public static double resyncWindowTop = 98;


    public static double kP = 0.007;
    public static double kD = 0.000016;
    public static double kS = 0.1;
    public static double kV = 0.0003;      // power per tick/s of target motion, ~1 / turret top speed
    public static double maxPower = 0.8;
    public static double wrapPower = 1;    // max power while error > wrapError, so wrapping around is fast
    public static double wrapError = 66;   // ~90 deg
    public static double tolerance = 0.74; // ~1 deg

    // aiming
    public static double pivotForward = -1.5, pivotLeft = 0;
    public static double cameraYawOffset = 0; // deg
    public static double maxCorrectionSpeed = 44; // ticks/s (~60 deg/s), limelight ignored above this

    static LongSupplier clock = System::nanoTime;

    private final DcMotorEx motor;
    private final AnalogInput encoder;

    private boolean enabled = false;
    private boolean tracking = false;
    private double target = 0;
    private double targetRate = 0;
    private boolean clamped = false;
    private double openLoopPower = Double.NaN; // not NaN = fixed power, no PID (for tuning the feedforward)

    private double position = 0, velocity = 0, power = 0;
    private double voltage = 0, encoderDegrees = 0;

    // raw motor encoder count (direction not applied) when the shooter faces forward. static so it carries over
    // from auto to teleop, NaN until the first Turret after the app starts
    private static double zeroTicks = Double.NaN;

    // last turret angle, kept through restarts. the abs encoder reads the same at two turret angles, this says which
    private final SavedAngle lastAngle = new SavedAngle(new File(AppUtil.FIRST_FOLDER, "turret-angle.txt"));

    private final GoalAngleFilter angleFilter = new GoalAngleFilter();
    private double odometryAngle = 0;
    private double limelightAngle = Double.NaN;
    private double fusedAngle = Double.NaN; // deg, GoalAngleFilter output (FUSED aim source only)
    private Pose lastAimPose = null;
    private long lastAimNanos = 0;

    // a limelight frame is ~30-150 ms old by the time aim() gets it, so its tx has to be compared with where
    // the turret (and the robot) were when the image was taken, not where they are now. otherwise while the
    // turret turns the goal looks like it moved ahead of it, the target runs away and it jerks back and forth.
    // where it was then is estimated from its velocity: position - velocity * how old the frame is
    private long positionNanos = 0;          // when position / velocity were read
    private double latencyCompensation = 0;  // deg, turret now - turret when the last frame was taken

    // deg added to the goal angle after the filter (shoot on the move, see SOTMTest). 0 = aim straight at the goal
    private double aimOffset = 0;
    private int wraps = 0; // times tracking has wrapped (swung a full turn at a limit)

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "turret");
        encoder = hardwareMap.get(AnalogInput.class, "encoder");

        // keep this FORWARD, motorReversed does the flipping so it can be changed live
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // doesn't reset the count
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (Double.isNaN(zeroTicks)) resync();
        else readMotor();
        stop();
    }

    public static double ticksPerTurretRev() {
        return motorTicksPerRev * gearRatio;
    }

    public static double degreesToTicks(double degrees) {
        return degrees * ticksPerTurretRev() / 360;
    }

    public static double ticksToDegrees(double ticks) {
        return ticks * 360 / ticksPerTurretRev();
    }

    // any value -> (-period / 2, period / 2]
    static double wrap(double value, double period) {
        double a = value % period;
        if (a > period / 2) a -= period;
        if (a <= -period / 2) a += period;
        return a;
    }

    private double direction() {
        return motorReversed ? -1 : 1;
    }

    private double rawMotorTicks() {
        return motor.getCurrentPosition();
    }


    // reads the abs encoder once and caches it. only resync() and testers need this, not standard loop
    public void readAbsolute() {
        voltage = encoder.getVoltage();
        double span = Math.max(maxVoltage - minVoltage, 1e-3);
        double deg = Range.clip((voltage - minVoltage) / span, 0, 1) * 360;
        if (encoderReversed) deg = 360 - deg;
        encoderDegrees = deg % 360;
    }

    // turret deg from forward according to the abs encoder alone. it repeats every 360 / encoderGearRatio deg
    // (~197 at 97/53), so it's put in the one repeat that ends at resyncWindowTop: -98 to +98 deg by default.
    // only right inside that window
    public double getAbsoluteAngle() {
        double angle = GoalAngleFilter.wrap(encoderDegrees - encoderOffset) / encoderGearRatio;
        double period = 360 / encoderGearRatio, top = absoluteWindowTop();
        return angle - period * Math.ceil((angle - top) / period);
    }

    // deg, top of the range getAbsoluteAngle() is right in. the bottom is this - 360 / encoderGearRatio
    public static double absoluteWindowTop() {
        return resyncWindowTop;
    }

    // turret deg the motor encoder and the abs encoder disagree by (mod one abs encoder turn). should stay ~0
    // as the turret moves anywhere. if it grows as you turn, motorTicksPerRev / gearRatio / encoderGearRatio
    // is wrong. if it jumps, a belt or gear slipped
    public double getAbsoluteCheck() {
        double expected = encoderOffset + getAngle() * encoderGearRatio;
        return GoalAngleFilter.wrap(encoderDegrees - expected) / encoderGearRatio;
    }

    private static final double LIMIT_SLOP = 5; // deg, the turret can stop a little past a limit

    // turret angles that give the same abs encoder reading are 360 / encoderGearRatio deg apart (~197 at 97/53).
    // takes one of them and returns the one inside the limits closest to the last saved angle. within ~12 deg of
    // forward only one fits the limits, so starting forward always works, whatever was saved
    static double closestToSaved(double angle, double saved) {
        if (Double.isNaN(saved)) return angle;
        double period = 360 / encoderGearRatio;
        double min = ticksToDegrees(minTicks) - LIMIT_SLOP, max = ticksToDegrees(maxTicks) + LIMIT_SLOP;
        double best = Double.NaN;
        for (double a = angle + period * Math.ceil((min - angle) / period); a <= max; a += period) {
            if (Double.isNaN(best) || Math.abs(a - saved) < Math.abs(best - saved)) best = a;
        }
        return Double.isNaN(best) ? angle : best;
    }

    // sets the motor encoder zero from the abs encoder and the last saved angle. wrong only if the turret was turned
    // more than ~98 deg by hand since then and isn't facing forward. with nothing saved it has to be in
    // getAbsoluteAngle()'s window (-98 to +98 deg at 97/53 by default)
    public void resync() {
        readAbsolute();
        double angle = closestToSaved(getAbsoluteAngle(), lastAngle.read());
        zeroTicks = rawMotorTicks() - direction() * degreesToTicks(angle);
        readMotor();
    }

    // turret is facing forward now
    public void zeroHere() {
        readAbsolute();
        encoderOffset = encoderDegrees;
        resync();
    }

    // ---------------- commands ----------------

    // hold a position in ticks, stops tracking
    public void setTarget(double ticks) {
        tracking = false;
        targetRate = 0;
        enabled = true;
        openLoopPower = Double.NaN;
        updateTarget(ticks);
    }

    public void setTargetDegrees(double degrees) {
        setTarget(degreesToTicks(degrees));
    }

    public void startTracking() {
        if (!tracking) target = position; // unwrap() starts from where the turret is
        tracking = true;
        enabled = true;
        openLoopPower = Double.NaN;
    }

    // fixed power, no PID, for the auto tuner's feedforward sweep. + = left like everything else.
    // the soft limits in periodic() still cut it at minTicks / maxTicks. setTarget / startTracking / stop end it
    public void setOpenLoopPower(double power) {
        tracking = false;
        targetRate = 0;
        enabled = true;
        openLoopPower = Range.clip(power, -1, 1);
    }

    public boolean isOpenLoop() {
        return !Double.isNaN(openLoopPower);
    }

    public void stop() {
        tracking = false;
        enabled = false;
        targetRate = 0;
        openLoopPower = Double.NaN;
        setPower(0);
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
        // angle from then (position was read a loop ago, so back it up from that read), and shift by how much
        // the robot's motion has moved the goal since then. limelight-only doesn't trust pedro for the shift
        double measurement = Double.NaN;
        if (!Double.isNaN(limelightAngle)) {
            // not clamped at 0: position is from LAST loop's periodic(), so a frame taken after that read has a
            // negative age and the turret is extrapolated forward to it instead of using the stale position
            double turretAge = (positionNanos - captureNanos) / 1e9;
            double turretThen = position - velocity * turretAge;
            latencyCompensation = ticksToDegrees(position - turretThen);

            double frameAge = Math.max(0, (now - captureNanos) / 1e9);
            double motionRate = lastLoop ? motion / dt : 0; // deg/s the robot is moving the goal
            double shift = aimSource == AimSource.LIMELIGHT ? 0 : motionRate * frameAge;

            measurement = GoalAngleFilter.wrap(ticksToDegrees(turretThen) + cameraYawOffset - limelightAngle + shift);
            if (Math.abs(velocity) > maxCorrectionSpeed) measurement = Double.NaN;
            this.limelightAngle = measurement;
        }

        double before = target;
        switch (aimSource) {
            case ODOMETRY:
                // pedro only, the limelight is still read above but only for telemetry
                targetRate = lastLoop ? degreesToTicks(motion) / dt : 0;
                updateTarget(unwrap(degreesToTicks(odometryAngle + aimOffset)));
                break;
            case LIMELIGHT:
                // limelight only: no feedforward (that comes from pedro), hold the last target between frames
                targetRate = 0;
                if (!Double.isNaN(measurement)) updateTarget(unwrap(degreesToTicks(measurement + aimOffset)));
                break;
            default:
                targetRate = lastLoop ? degreesToTicks(motion) / dt : 0;
                fusedAngle = angleFilter.update(odometryAngle, measurement);
                updateTarget(unwrap(degreesToTicks(fusedAngle + aimOffset)));
        }
        // a jump of more than half a turn in one loop is unwrap() switching sides at a limit
        if (Math.abs(target - before) > ticksPerTurretRev() / 2) wraps++;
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
    private double unwrap(double ticks) {
        double turn = ticksPerTurretRev();
        double min = minTicks - wrapBuffer, max = maxTicks + wrapBuffer;
        double best = Double.NaN;
        for (double c = ticks + turn * Math.ceil((min - ticks) / turn); c <= max; c += turn) {
            if (Double.isNaN(best) || Math.abs(c - target) < Math.abs(best - target)) best = c;
        }
        if (!Double.isNaN(best)) return best;

        // limits less than a turn apart and the goal is in the gap between them: stay at the limit we're already
        // at. picking the limit nearest the goal would flip sides every time the goal crosses the middle of the gap
        return Math.abs(target - minTicks) < Math.abs(target - maxTicks) ? minTicks : maxTicks;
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
        readMotor();
        lastAngle.update(getAngle(), positionNanos);

        if (!enabled) {
            setPower(0);
            return;
        }

        if (isOpenLoop()) {
            double out = openLoopPower;
            if ((position >= maxTicks && out > 0) || (position <= minTicks && out < 0)) out = 0;
            setPower(out);
            return;
        }

        double error = target - position;

        // d(error)/dt from the hub's measured velocity instead of differencing the error, so target jumps
        // (setTarget, limelight corrections) don't kick it
        double derivative = targetRate - velocity;

        double out = kP * error + kD * derivative + kV * targetRate;
        if (Math.abs(error) > tolerance) out += kS * Math.signum(error);
        double limit = Math.abs(error) > wrapError ? wrapPower : maxPower;
        out = Range.clip(out, -limit, limit);

        if ((position >= maxTicks && out > 0) || (position <= minTicks && out < 0)) out = 0;

        setPower(out);
    }

    private void updateTarget(double ticks) {
        double clipped = Range.clip(ticks, minTicks, maxTicks);
        clamped = clipped != ticks;
        target = clipped;
    }

    private void readMotor() {
        position = direction() * (rawMotorTicks() - zeroTicks);
        velocity = direction() * motor.getVelocity();
        positionNanos = clock.getAsLong();
    }

    // power changes smaller than this aren't sent to the hub (each write is a hub command). 0 is always sent
    public static double powerDeadband = 0.002;
    private double sentPower = Double.NaN; // with direction applied

    private void setPower(double p) {
        power = p;
        double out = direction() * p;
        boolean small = Math.abs(out - sentPower) < powerDeadband; // false while sentPower is NaN
        if (small && !(out == 0 && sentPower != 0)) return;
        sentPower = out;
        motor.setPower(out);
    }


    // raw motor encoder count, no zero or direction applied
    public double getMotorTicks() {
        return rawMotorTicks();
    }

    // from the last readAbsolute()
    public double getVoltage() {
        return voltage;
    }

    // abs encoder reading 0-360 deg, from the last readAbsolute()
    public double getEncoderDegrees() {
        return encoderDegrees;
    }

    // ticks from forward
    public double getPosition() {
        return position;
    }

    // deg from forward
    public double getAngle() {
        return ticksToDegrees(position);
    }

    // ticks/s
    public double getVelocity() {
        return velocity;
    }

    public double getTarget() {
        return target;
    }

    public double getTargetDegrees() {
        return ticksToDegrees(target);
    }

    public double getError() {
        return target - position;
    }

    public double getPower() {
        return power;
    }

    // ticks/s
    public double getTargetRate() {
        return targetRate;
    }

    public boolean isClamped() {
        return clamped;
    }

    public boolean atTarget() {
        return enabled && !isOpenLoop() && !clamped && Math.abs(getError()) < tolerance;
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

    public CommandBuilder toTarget(double ticks) {
        return Commands.instant(() -> setTarget(ticks));
    }

    public CommandBuilder toTargetDegrees(double degrees) {
        return Commands.instant(() -> setTargetDegrees(degrees));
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
