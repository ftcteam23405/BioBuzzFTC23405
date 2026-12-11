package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

import org.firstinspires.ftc.teamcode.commandbase.util.GoalDistanceFilter;

import smile.interpolation.Interpolation;
import smile.interpolation.LinearInterpolation;

@Configurable
@Config
public class Shooter {


    // tune with ShooterAutoTuner
    public static double kS = 0.1355;      // power to overcome friction
    public static double kV = 0.0003964;   // linear term for ff
    public static double kP = 0.00023;
    public static double tolerance = 20; // ticks/s
    public static double nominalVoltage = 12;



    //nothing should ever be mirrored
    public static double goalX = 57.5;
    public static double audienceGoalY = 50;
    public static double farGoalY = 91;
    public static double goalSwitchMargin = 6; // in. the other goal has to be this much closer before we switch to it,
    // flips which tag ids belong to the audience vs far cell (Robot.cellTags), per alliance. turn on if seeing the
    // near cell's tags makes the goal jump to the far one (ShooterTuner: limelight distance stays put but the
    // pinpoint distance jumps to the OTHER goal's number). red confirmed swapped on the field, blue swapped to match
    public static boolean swapRedCellTags = true;
    public static boolean swapBlueCellTags = true;


    // distance -> target velocity and distance -> hood servo position, two separate linear interpolations
    // on the same distances. distances must be increasing. build them with ShooterTuner, it prints these
    // lines ready to paste. placeholder hoods are all closePos, so the hood doesn't move until this is tuned
    private static final double[] DISTANCES = {57.7, 60.5, 67.0, 78.1};
    private static final double[] VELOCITIES = {1440, 1450, 1450, 1560};
    private static final double[] HOODS = {0.94, 0.94, 0.94, 0.94};
    private static final Interpolation velocityTable = new LinearInterpolation(DISTANCES, VELOCITIES);
    private static final Interpolation hoodTable = new LinearInterpolation(DISTANCES, HOODS);

    // true = the hood follows the table whenever the velocity follows the distance (setVelocityFromDistance/applyTable)
    public static boolean autoHood = true;

    private final DcMotorEx shooterMotor;  // shooter1, the only shooter motor

    private Servo hood;
    private double hoodPos = Double.NaN; // last position sent to the hood, NaN so the first one always goes through

    public static double closePos = 0.94;

    private final List<VoltageSensor> voltageSensors;

    // only read voltage every period cuz we want low loop time
    private static final double VOLTAGE_PERIOD = 0.1; // s
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double batteryVoltage = Double.NaN;

    private double targetVelocity = 0;
    private boolean tracking = false; // true = velocity follows distance to goal
    private double openLoopPower = Double.NaN; // not NaN = fixed power, no PID (for tuning the feedforward)
    private double power = 0;

    // pedro pose + limelight = filtered ground distance
    private final GoalDistanceFilter distanceFilter = new GoalDistanceFilter();
    private double goalDistance = 0;
    private double distanceOffset = 0; // in, added to the filtered distance before the table (shoot on the move)

    // raw readings from the last update, for telemetry
    private double odometryDistance = 0;
    private double limelightDistance = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter1");
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);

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

    // get lowest hub voltage
    public double getBatteryVoltage() {
        if (Double.isNaN(batteryVoltage) || voltageTimer.seconds() > VOLTAGE_PERIOD) {
            voltageTimer.reset();
            double lowest = Double.NaN;
            for (VoltageSensor sensor : voltageSensors) {
                double voltage = sensor.getVoltage();
                if (voltage > 0 && (Double.isNaN(lowest) || voltage < lowest)) lowest = voltage;
            }
            batteryVoltage = Double.isNaN(lowest) ? nominalVoltage : lowest;
        }
        return batteryVoltage;
    }

    private void setPower(double power) {
        this.power = power;
        shooterMotor.setPower(power);
    }

    public double getPower() {
        return power;
    }


    // target vel from the pinpoint distance only (no limelight reading, the filter just follows pedro)
    public void setVelocityFromDistance(Pose robot) {
        setVelocityFromDistance(robot, closestGoal(robot), Double.NaN);
    }

    public void setVelocityFromDistance(Pose robot, Pose goal) {
        setVelocityFromDistance(robot, goal, Double.NaN);
    }

    // do not pass distanceToGoal() here, it has to be NaN except on a new frame
    public void setVelocityFromDistance(Pose robot, double limelightDistance) {
        setVelocityFromDistance(robot, closestGoal(robot), limelightDistance);
    }

    // limelightDistance must come from that goal's tags, see Limelight.freshDistanceToGoal(int[])
    public void setVelocityFromDistance(Pose robot, Pose goal, double limelightDistance) {
        updateDistance(robot, goal, limelightDistance);
        applyTable(goalDistance + distanceOffset);
    }

    // target vel from ll distance only (no pedro), still filtered
    public void setVelocityFromDistance(double distance) {
        if (Double.isNaN(distance)) return; // keep the last target instead of spinning at garbage

        this.limelightDistance = distance;
        goalDistance = distanceFilter.update(distance);
        applyTable(goalDistance + distanceOffset);
    }

    // runs the distance filter without touching the velocity or hood, returns the fused distance
    // (ShooterTuner calls this every loop so the fused distance is warm even while it sets the velocity by hand)
    public double updateDistance(Pose robot, Pose goal, double limelightDistance) {
        odometryDistance = robot.distance(goal);
        if (!Double.isNaN(limelightDistance)) this.limelightDistance = limelightDistance;

        // pedro dx moves the estimate, the limelight pulls it back when a tag is visible
        goalDistance = distanceFilter.update(robot, goal, limelightDistance);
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

    // call after follower.setPose() mid-match, or the filter reads the jump as motion
    public void resetFilter() {
        distanceFilter.reset();
        goalDistance = 0;
        odometryDistance = 0;
        limelightDistance = Double.NaN;
    }

    // how much the distance (inches) changed from pedro on last update
    public double getFilterDx() {
        return distanceFilter.getDx();
    }

    // ll readings ignored in a row for being too far from the prediction
    public int getFilterRejects() {
        return distanceFilter.getRejects();
    }

    // ll frames the filter has actually blended in
    public int getFilterCorrections() {
        return distanceFilter.getCorrections();
    }

    // in, added to the filtered distance before the velocity lookup. the filter still sees the real goal.
    // set it every loop before setVelocityFromDistance(), or 0 to turn it off (see SOTMTest)
    public void setDistanceOffset(double inches) {
        distanceOffset = inches;
    }

    public double getDistanceOffset() {
        return distanceOffset;
    }

    // filtered distance, inches
    public double getGoalDistance() {
        return goalDistance;
    }

    public double getOdometryDistance() {
        return odometryDistance;
    }

    // last limelight reading the filter was given, NaN if it hasn't had one yet
    public double getLimelightDistance() {
        return limelightDistance;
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
