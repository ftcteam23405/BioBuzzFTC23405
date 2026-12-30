package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import smile.interpolation.Interpolation;
import smile.interpolation.LinearInterpolation;

@Configurable
@Config
public class Shooter {


    // tune with ShooterAutoTuner
    public static double kS = 0.13142;    // power to overcome friction
    public static double kV = 0.00037144; // linear term for ff
    public static double kP = 0.0062;
    public static double tolerance = 10; // ticks/s
    public static double nominalVoltage = 12;



    //nothing should ever be mirrored
    // the goal is the bottom front edge of the raised cell's opening, 19.3 in from the field center along the floor (from
    // the game manual). every shooting distance is measured from the robot's center to here
    public static double goalX = 57.5;
    public static double audienceGoalY = 51.2;
    public static double farGoalY = 89.8;
    public static double goalSwitchMargin = 6; // in. the other goal has to be this much closer before we switch to it,
    // flips which tag ids belong to the audience vs far cell (Robot.cellTags), per alliance. off = the game manual's
    // layout: red audience 34-37, red far 30-33, blue audience 38-41, blue far 42-45. only turn on if the stickers on
    // the hive are really the other way around (each one has its side printed on it). careful when checking with the
    // camera: from the raised cell's side you can see the lowered cell's tags too
    public static boolean swapRedCellTags = false;
    public static boolean swapBlueCellTags = false;


    // distance -> target velocity and distance -> hood servo position, two separate linear interpolations
    // on the same distances. distances must be increasing. from the shots filmed on 2026-12-26 with kP 0.0062, at the
    // distance where the most balls would go in the hive. calculated from the filmed paths. at a
    // real hive on 2026-12-27, 11 shots at 1400 and 0.80 took the same path as at home, but this table wasn't used yet.
    // 0.80 at 1400 and 0.94 at 1400 both go in from 53.3 to 57.3 in, so that's where the hood moves.
    // these are from the robot's center to the goal. the videos give the distance from where the ball leaves the shooter,
    // 0.85 in in front of the turret's center (shooter side plates measured 85 mm in front, the ball 2.5 in behind their
    // edge in the videos), so 0.8 in is added. the turret's center is 1.5 in behind the robot's, so they're up to 1.5 in
    // off depending on which way the robot faces.
    // 85.8 in is the least certain: 1 of its 12 shots was filmed all the way down, and it could be up to 6 in too far.
    // to replace them, shoot at a real hive with ShooterTuner, it prints these lines ready to paste
    private static final double[] DISTANCES = {36.3, 55.3, 57.3, 71.8, 85.8};
    private static final double[] VELOCITIES = {1300, 1400, 1400, 1500, 1600};
    private static final double[] HOODS = {0.80, 0.80, 0.94, 0.94, 0.94};
    private static final Interpolation velocityTable = new LinearInterpolation(DISTANCES, VELOCITIES);
    private static final Interpolation hoodTable = new LinearInterpolation(DISTANCES, HOODS);

    // true = the hood follows the table whenever the velocity follows the distance (setVelocityFromDistance/applyTable)
    public static boolean autoHood = true;

    private final DcMotorEx shooterMotor;  // shooter1, the only shooter motor

    private Servo hood;
    private double hoodPos = Double.NaN; // last position sent to the hood, NaN so the first one always goes through

    public static double closePos = 0.8;

    private LynxModule controlHub; // null if there isn't one

    // only read voltage every period cuz we want low loop time
    private static final double VOLTAGE_PERIOD = 0.1; // s
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double batteryVoltage = Double.NaN;

    private double targetVelocity = 0;
    private boolean tracking = false; // true = velocity follows distance to goal
    private double openLoopPower = Double.NaN; // not NaN = fixed power, no PID (for tuning the feedforward)
    private double power = 0;

    // pinpoint (pedro pose) ground distance from the robot's center to the goal, no limelight
    private double goalDistance = 0;
    private double distanceOffset = 0; // in, added to the distance before the table (shoot on the move)

    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter1");
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            if (hub.isParent()) controlHub = hub;
        }

        hood = hardwareMap.get(Servo.class, "hood");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        stop();
    }

    // spin at a fixed velocity, stops distance tracking
    public void setTargetVelocity(double velocity) {
        tracking = false;
        openLoopPower = Double.NaN;
        targetVelocity = Math.max(0, velocity);
    }

    // fixed power with no feedforward or PID, until stop() or setTargetVelocity(). for ShooterAutoTuner
    public void setOpenLoopPower(double power) {
        tracking = false;
        targetVelocity = 0;
        openLoopPower = Range.clip(power, 0, 1);
    }

    public void startTracking() {
        tracking = true;
        openLoopPower = Double.NaN;
    }

    public void stop() {
        setTargetVelocity(0);
        setPower(0);
    }

    public boolean isTracking() {
        return tracking;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    // shooter1 is the only shooter motor, the PID and atTarget() use its velocity
    public double getVelocity() {
        return shooterMotor.getVelocity();
    }

    // encoder ticks. getVelocity() comes in steps of 20 ticks/s, so shot lab uses this to see small slowdowns
    public double getPosition() {
        return shooterMotor.getCurrentPosition();
    }

    public boolean atTarget() {
        return (targetVelocity > 0) && Math.abs(targetVelocity - getVelocity()) < tolerance;
    }

    public void periodic() {
        if (!Double.isNaN(openLoopPower)) {
            setPower(openLoopPower);
            return;
        }

        if (targetVelocity == 0) {
            setPower(0);
            return;
        }

        double feedforward = kS + kV * targetVelocity;
        double feedback = kP * (targetVelocity - getVelocity());

        double compensation = nominalVoltage / getBatteryVoltage();

        setPower(Range.clip((feedforward + feedback) * compensation, 0, 1));
    }

    // the control hub's voltage, because shooter1 is plugged into it. the expansion hub reads lower while the intake
    // and transfer run, and correcting for that gave the flywheel too much power
    public double getBatteryVoltage() {
        if (Double.isNaN(batteryVoltage) || voltageTimer.seconds() > VOLTAGE_PERIOD) {
            voltageTimer.reset();
            double voltage = controlHub == null ? Double.NaN : controlHub.getInputVoltage(VoltageUnit.VOLTS);
            batteryVoltage = voltage > 0 ? voltage : nominalVoltage;
        }
        return batteryVoltage;
    }

    // power changes smaller than this aren't sent to the hub (each write is a hub command). ~5 ticks/s, well
    // under tolerance. 0 is always sent so it can't get stuck at a tiny power
    public static double powerDeadband = 0.002;
    private double sentPower = Double.NaN;

    private void setPower(double power) {
        this.power = power;
        boolean small = Math.abs(power - sentPower) < powerDeadband; // false while sentPower is NaN
        if (small && !(power == 0 && sentPower != 0)) return;
        sentPower = power;
        shooterMotor.setPower(power);
    }

    public double getPower() {
        return power;
    }

    // motor current draw in amps. not part of the bulk read, each call is its own hub command, so only
    // call it for telemetry, not every loop
    public double getCurrent() {
        return shooterMotor.getCurrent(CurrentUnit.AMPS);
    }


    // target vel from the pinpoint distance to the closest goal
    public void setVelocityFromDistance(Pose robot) {
        setVelocityFromDistance(robot, closestGoal(robot));
    }

    // target vel from the pinpoint distance to this goal
    public void setVelocityFromDistance(Pose robot, Pose goal) {
        updateDistance(robot, goal);
        applyTable(goalDistance + distanceOffset);
    }

    // target vel from a distance you already have
    public void setVelocityFromDistance(double distance) {
        if (Double.isNaN(distance)) return; // keep the last target instead of spinning at garbage

        goalDistance = distance;
        applyTable(goalDistance + distanceOffset);
    }

    // updates the pinpoint distance without touching the velocity or hood, returns it
    public double updateDistance(Pose robot, Pose goal) {
        goalDistance = robot.distance(goal);
        return goalDistance;
    }

    // target velocity and hood from the tables at this distance
    public void applyTable(double distance) {
        targetVelocity = velocityFor(distance);
        if (autoHood) setHoodPos(hoodFor(distance));
    }

    //helper for vel lookup, clamped to the ends of the table
    public static double velocityFor(double distance) {
        double d = Range.clip(distance, DISTANCES[0], DISTANCES[DISTANCES.length - 1]);
        return velocityTable.interpolate(d);
    }

    // the tables are clamped outside these distances, so the shot would be short or long
    public static double minDistance() {
        return DISTANCES[0];
    }

    public static double maxDistance() {
        return DISTANCES[DISTANCES.length - 1];
    }

    // helper for hood lookup, clamped to the ends of the table
    public static double hoodFor(double distance) {
        double d = Range.clip(distance, DISTANCES[0], DISTANCES[DISTANCES.length - 1]);
        return Range.clip(hoodTable.interpolate(d), 0, 1);
    }

    // the one of our 2 cells that's closer to the robot
    public static Pose closestGoal(Pose robot) {
        return closestGoal(robot, null);
    }

    // sticks with current goal, null for none
    public static Pose closestGoal(Pose robot, Pose current) {
        Pose audienceGoal = new Pose(goalX, audienceGoalY);
        Pose farGoal = new Pose(goalX, farGoalY);
        double toAudience = robot.distance(audienceGoal);
        double toFar = robot.distance(farGoal);

        if (current != null && current.x() == goalX) {
            if (current.y() == audienceGoalY && toAudience < toFar + goalSwitchMargin) return audienceGoal;
            if (current.y() == farGoalY && toFar < toAudience + goalSwitchMargin) return farGoal;
        }
        return toAudience < toFar ? audienceGoal : farGoal;
    }

    // in, added to the distance before the velocity lookup.
    // set it every loop before setVelocityFromDistance(), or 0 to turn it off (see SOTMTest)
    public void setDistanceOffset(double inches) {
        distanceOffset = inches;
    }

    public double getDistanceOffset() {
        return distanceOffset;
    }

    // pinpoint distance to the goal from the last update, inches
    public double getGoalDistance() {
        return goalDistance;
    }

    // spins up and keeps adjusting velocity to the distance from the goal
    public CommandBuilder spinUp() {
        return Commands.instant(this::startTracking);
    }


    public CommandBuilder spinUp(double velocity) {
        return Commands.instant(() -> setTargetVelocity(velocity));
    }

    public CommandBuilder spinDown() {
        return Commands.instant(this::stop);
    }

    public CommandBuilder waitUntilAtTarget() {
        return Commands.waitUntil(this::atTarget);
    }

    // only writes when the position changes, it gets called every loop
    public void setHoodPos(double pos) {
        if (pos == hoodPos) return;
        hoodPos = pos;
        hood.setPosition(pos);
    }

    // last position sent to the hood, NaN if it hasn't been set yet
    public double getHoodPos() {
        return hoodPos;
    }

    public void closeHood() {
        setHoodPos(closePos);
    }
}
