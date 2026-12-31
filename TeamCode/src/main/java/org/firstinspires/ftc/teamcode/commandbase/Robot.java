package org.firstinspires.ftc.teamcode.commandbase;

import static com.pedropathing.ivy.groups.Groups.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Light;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.ShooterLatch;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.TransferLatch;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.ComplementaryPoseFilter;
import org.firstinspires.ftc.teamcode.commandbase.util.PoseTracker;
import org.firstinspires.ftc.teamcode.commandbase.util.RobotLogger;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

//class where all robot mechanisms and routines are handled
// Structure: Subsystems & Commands -> Robot Class -> Teleop
public class Robot {
    public final Intake intake;
    public final TransferLatch transferLatch;
    public final ShooterLatch shooterLatch; // only teleop uses it for now, the autos still use the transfer latch
    public final Shooter shooter;
    public final Turret turret;
    public final Limelight limelight;
    public final Follower follower;
    public final Light light;
    public final FlowerIntake flowerMech;
    public final Transfer transfer;
    public final RobotLogger log;
    public final PoseTracker poses; // odometry vs limelight vs filter, only logged (and shown live) for now
    public Alliance alliance;

    private final List<LynxModule> hubs;
    private final com.pedropathing.utils.Timer loopTimer = new com.pedropathing.utils.Timer();
    private static Pose endPose = new Pose(70.5, 70.5, 0);
    private Pose aimAt = null; // set by aimAt(), null = pick the goal every loop like normal
    private Pose goal = null; //alliance goal the shooter and turret are aiming at, picked every loop
    public double loops = 0, lastLoop = 0, loopTime = 0;

    // ms each part of the last periodic() took, for finding what's slow. a hub's bulk read is counted in
    // whichever part reads from that hub first (sensors / shooter / turret), the pinpoint read is in drive
    private double driveMs, sensorsMs, limelightMs, shooterMs, turretMs, logMs, periodicMs;
    private double loopMs; // start of the last periodic() to the start of this one
    private double worstLoopMs = 0, worstLoopWindowMs = 0; // longest loop in the last averaging window
    private long lastPeriodicNanos = 0;


    public static double cornerX = 8.5, cornerY = 135, cornerHeadingDeg = 0;

    private boolean turretKilled = false; // kill switch: turret holds at 0 and stops tracking the goal

    public Robot(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        intake = new Intake(hardwareMap);
        transferLatch = new TransferLatch(hardwareMap);
        shooterLatch = new ShooterLatch(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        limelight = new Limelight(hardwareMap, alliance);
        follower = Constants.create(hardwareMap);
        light = new Light(hardwareMap);
        flowerMech = new FlowerIntake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            // MANUAL: one bulk read per hub per loop, cleared at the top of periodic(). AUTO starts a new bulk
            // read whenever something is read twice (telemetry re-reading the shooter velocity, isFull(), ...)
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        log = new RobotLogger(alliance);
        poses = new PoseTracker(alliance, new ComplementaryPoseFilter()); // swap the filter here

        loopTimer.reset();

        periodic();
    }

    public void periodic() {
        long start = System.nanoTime();

        // new readings for this loop. everything after this (and telemetry after periodic()) reads the cache,
        // so a value can be read as many times as you want without another hub command
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        if (lastPeriodicNanos != 0) {
            loopMs = (start - lastPeriodicNanos) / 1e6;
            worstLoopWindowMs = Math.max(worstLoopWindowMs, loopMs);
        }
        lastPeriodicNanos = start;

        loops++;

        if (loops > 10) { //for ref, 50hz is a solid loop time
            double now = loopTimer.get(TimeUnit.MILLISECONDS);
            loopTime = (now - lastLoop) / loops;
            lastLoop = now;
            loops = 0;
            worstLoopMs = worstLoopWindowMs;
            worstLoopWindowMs = 0;
        }

        // while tracking, setVelocityFromDistance() below drives the hood from the table instead
        if (!shooter.isTracking())
            shooter.closeHood();

        follower.update();
        long t = System.nanoTime();
        driveMs = (t - start) / 1e6;

//        if (!shooter.atTarget()) {
//            light.notAtRPM();
//        } else {
//            light.toAtTargetColor();
//        }

        if (transfer.isFull()) {
            light.toFull();
        } else {
            light.notFull();
        }
        long t2 = System.nanoTime();
        sensorsMs = (t2 - t) / 1e6;
        t = t2;

        //use tags pipeluine while the shooter or turret is tracking
        if (shooter.isTracking() || turret.isTracking())
            limelight.switchToShootPipeline();

        //everything below uses what ll just cached
        limelight.periodic();
        t2 = System.nanoTime();
        limelightMs = (t2 - t) / 1e6;
        t = t2;

        // one goal, picked once per loop so the shooter and turret always agree. only that goal's tags go to
        // the filters. the limelight picks it when one of our cells is in view (the raised one if both are), so
        // a wrong pedro pose can't make the filters ignore the tags. pedro's pick is only the fallback with no
        // tag in view. ODOMETRY (pedro-only testing) always uses pedro's pick
        Pose pose = follower.pose();
        Pose seen = turret.getAimSource() != Turret.AimSource.ODOMETRY ? visibleGoal() : null;
        goal = aimAt != null ? aimAt : seen != null ? seen : Shooter.closestGoal(pose, goal);
        int[] goalTags = cellTags(goal);


        // shooter distance is pinpoint only (pedro pose -> goal). the limelight only corrects the turret angle
        if (shooter.isTracking())
            shooter.setVelocityFromDistance(pose, goal);
        shooter.periodic();
        t2 = System.nanoTime();
        shooterMs = (t2 - t) / 1e6;
        t = t2;


        turret.aim(pose, goal, limelight.freshAngle(goalTags), limelight.getFrameCaptureNanos());
        turret.periodic();
        t2 = System.nanoTime();
        turretMs = (t2 - t) / 1e6;
        t = t2;

        poses.update(System.nanoTime(), pose, turret.getAngle(),
                limelight.hasNewTagFrame() ? limelight.tagReadings() : null, limelight.hasTarget(),
                limelight.getFrameCaptureNanos(), limelight.turretFromAllTags());
        logEverything(pose);
        t2 = System.nanoTime();
        logMs = (t2 - t) / 1e6;
        periodicMs = (t2 - start) / 1e6;
    }

    // everything here is already cached for this loop, so it's cheap. the exceptions are the battery (a hub read
    // every 0.1 s, the shooter does the same one while it's spinning) and the shooter velocity, which can cost
    // a bulk read while the shooter is off. don't add motor currents here, each one is its own hub command
    private void logEverything(Pose pose) {
        poses.log(log);

        log.pose("Drive/Pose", pose);
        log.number("Drive/X", pose.x());
        log.number("Drive/Y", pose.y());
        log.number("Drive/HeadingDeg", Math.toDegrees(pose.heading()));
        log.text("Drive/Mode", String.valueOf(follower.mode()));
        log.number("Drive/PathCompletion", follower.completion());
        log.number("Drive/PathRemaining", follower.remainingDistance());

        log.bool("Shooter/Tracking", shooter.isTracking());
        log.number("Shooter/Target", shooter.getTargetVelocity());
        log.number("Shooter/Velocity", shooter.getVelocity());
        log.number("Shooter/Power", shooter.getPower());
        log.bool("Shooter/AtTarget", shooter.atTarget());
        log.number("Shooter/GoalDistance", shooter.getGoalDistance());
        log.number("Shooter/HoodPos", shooter.getHoodPos());
        log.number("Shooter/kP", Shooter.kP);
        log.number("Shooter/kS", Shooter.kS);
        log.number("Shooter/kV", Shooter.kV);

        // the robot's position with the turret's heading, so the field view shows where the shooter points
        log.pose("Turret/Pose", pose.withHeading(pose.heading() + Math.toRadians(turret.getAngle())));
        log.pose("Turret/Goal", goal);
        log.bool("Turret/Tracking", turret.isTracking());
        log.bool("Turret/Killed", turretKilled);
        log.number("Turret/AngleDeg", turret.getAngle());
        log.number("Turret/TargetDeg", turret.getTargetDegrees());
        log.number("Turret/ErrorDeg", turret.getError());
        log.number("Turret/VelocityDegPerSec", turret.getVelocity());
        log.bool("Turret/Wrapped", turret.isWrapped());
        log.number("Turret/EncoderDeg", turret.getEncoderDegrees());
        log.bool("Turret/AtTarget", turret.atTarget());
        log.bool("Turret/Clamped", turret.isClamped());
        log.number("Turret/Wraps", turret.getWraps());
        log.number("Turret/OdometryDeg", turret.getOdometryAngle());
        log.number("Turret/LimelightDeg", turret.getLimelightAngle());
        log.number("Turret/FusedDeg", turret.getFusedAngle());
        log.number("Turret/FilterRejects", turret.getFilterRejects());

        log.text("Limelight/Tags", limelight.visibleTagIds().toString());
        log.number("Limelight/Frames", limelight.getTagFrames());
        log.number("Limelight/LatencyMs", limelight.getFrameLatencyMs());
        log.number("Limelight/GoalDistance", limelight.distanceToGoal());
        log.number("Limelight/GoalAngleDeg", limelight.angle());

        log.number("Intake/Power", intake.getPower());
        log.number("Transfer/FrontPower", transfer.getFrontPower());
        log.number("Transfer/BackPower", transfer.getBackPower());
        log.bool("Transfer/BallAtFront", transfer.ballAtFront());
        log.bool("Transfer/BallAtBack", transfer.ballAtBack());
        log.bool("Transfer/Full", transfer.isFull());
        log.bool("TransferLatch/Open", transferLatch.isOpen());
        log.bool("ShooterLatch/Open", shooterLatch.isOpen());
        log.number("FlowerIntake/Pos", flowerMech.getPos());

        log.number("Robot/BatteryVolts", shooter.getBatteryVoltage());
        log.number("Loop/TotalMs", loopMs);
        log.number("Loop/DriveMs", driveMs);
        log.number("Loop/SensorsMs", sensorsMs);
        log.number("Loop/LimelightMs", limelightMs);
        log.number("Loop/ShooterMs", shooterMs);
        log.number("Loop/TurretMs", turretMs);
        log.number("Loop/LogMs", logMs); // last loop's, this one isn't done yet
    }

    // "drive 4.1 | sens 2.0 | ll 0.1 | shoot 1.2 | turret 2.3 | log 0.1 | total 9.8" in ms, from the last periodic()
    public String getLoopBreakdown() {
        return String.format(java.util.Locale.US,
                "drive %.1f | sens %.1f | ll %.1f | shoot %.1f | turret %.1f | log %.1f | total %.1f",
                driveMs, sensorsMs, limelightMs, shooterMs, turretMs, logMs, periodicMs);
    }

    // ms the robot's own periodic() took last loop. loop time - this = time spent in the opmode + telemetry
    public double getPeriodicMs() {
        return periodicMs;
    }

    // longest single loop in the last averaging window, catches spikes the average hides
    public double getWorstLoopMs() {
        return worstLoopMs;
    }

    public void setEnd() { //use at end of all autos
        endPose = follower.pose();
    }
    public Pose getEnd() {
        return endPose;
    }

    // turning in place doesn't change the distance, but the turret angle filter would read the heading
    // jump as the robot turning, so that one gets reset. 0 for both alliances, blue's frame is red's turned 180
    public void resetHeading() {
        follower.setPose(follower.pose().withHeading(0));
        turret.resetFilter();
        poses.reset();
    }

    // call after moving the robot's position with follower.setPose(), or the filters read the jump as motion
    public void setPose(Pose pose) {
        follower.setPose(pose);
        goal = null; // pick the closest goal fresh from the new pose
        turret.resetFilter();
        poses.reset();
    }

    public void relocalizeCorner() {
        setPose(new Pose(cornerX, cornerY, Math.toRadians(cornerHeadingDeg)));
    }

    // moves the pose to where MegaTag says the robot is. hold still for it. false = no raised tag in view, or not on
    // the MegaTag pipeline (limelight.useMegaTag(true)), and nothing changed
    public boolean relocalizeFromMegaTag() {
        Pose seen = poses.getMegaTag();
        if (seen == null) return false;
        setPose(seen);
        return true;
    }

    // adds a line only when the turret can't move
    public void showTurretWarning(Telemetry telemetry) {
        String warning = turret.getWarning();
        if (warning != null) telemetry.addLine(warning);
    }

    // turret kill switch. on: hold at 0 (forward) and stop tracking. off: go back to tracking the goal
    public void setTurretKilled(boolean killed) {
        turretKilled = killed;
        if (killed) turret.setTargetDegrees(0);
        else turret.startTracking();
    }

    public void toggleTurretKill() {
        setTurretKilled(!turretKilled);
    }

    public boolean isTurretKilled() {
        return turretKilled;
    }

    //audience cells are on the same end of the field for both alliances
    private static final int[] RED_FAR_TAGS = {30, 31, 32, 33};
    private static final int[] RED_AUDIENCE_TAGS = {34, 35, 36, 37};
    private static final int[] BLUE_AUDIENCE_TAGS = {38, 39, 40, 41};
    private static final int[] BLUE_FAR_TAGS = {42, 43, 44, 45};

    // the goal the shooter and turret are aiming at this loop
    public Pose getGoal() {
        return goal != null ? goal : Shooter.closestGoal(follower.pose());
    }

    // aim at this goal no matter what's closest or in view. null = back to picking it every loop
    public void aimAt(Pose goal) {
        aimAt = goal;
    }

    // whichever of our 2 cells has a tag in view, null if none of our tags are. from the raised cell's side the
    // lowered cell's tags can be in view too, and then it's the raised one
    private Pose visibleGoal() {
        return visibleGoal(limelight.tagReadings(), alliance);
    }

    // same thing without a Robot, for tuners that build their own subsystems
    public static Pose visibleGoal(List<Limelight.TagReading> tags, Alliance alliance) {
        Pose audience = new Pose(Shooter.goalX, Shooter.audienceGoalY);
        Pose far = new Pose(Shooter.goalX, Shooter.farGoalY);
        double audienceError = raisedCellError(tags, cellTags(audience, alliance));
        double farError = raisedCellError(tags, cellTags(far, alliance));

        if (Double.isNaN(audienceError)) return Double.isNaN(farError) ? null : far;
        return farError < audienceError ? far : audience; // false if farError is NaN
    }

    // our goal that's up, going by the tags in view: if they're on a lowered cell it's the other one. null if none are
    public static Pose raisedGoal(List<Limelight.TagReading> tags, Alliance alliance) {
        Pose seen = visibleGoal(tags, alliance);
        if (seen == null) return null;
        if (raisedCellError(tags, cellTags(seen, alliance)) <= PoseTracker.maxTagPositionErrorInches) return seen;
        return new Pose(Shooter.goalX, seen.y() == Shooter.farGoalY ? Shooter.audienceGoalY : Shooter.farGoalY);
    }

    // in, how far a cell's tags are on average from where they'd be if it was up. NaN if none are in view
    private static double raisedCellError(List<Limelight.TagReading> tags, int[] cell) {
        double sum = 0;
        int n = 0;
        for (Limelight.TagReading tag : tags) {
            for (int id : cell) {
                if (tag.id != id) continue;
                sum += Limelight.sight(tag).tagPositionError;
                n++;
            }
        }
        return n > 0 ? sum / n : Double.NaN;
    }

    private boolean anyVisible(int[] cell) {
        List<Integer> visible = limelight.visibleTagIds();
        for (int id : cell) {
            if (visible.contains(id)) return true;
        }
        return false;
    }

    // the ids from closestCellTags() the limelight can see right now. these are the only tags aiming uses
    public List<Integer> acceptedTagIds() {
        List<Integer> visible = limelight.visibleTagIds();
        List<Integer> accepted = new ArrayList<>();
        for (int id : closestCellTags()) {
            if (visible.contains(id)) accepted.add(id);
        }
        return accepted;
    }

    // tag ids on our alliance's cell that's closest to the robot (the one we're aiming at)
    public int[] closestCellTags() {
        return cellTags(goal != null ? goal : Shooter.closestGoal(follower.pose()));
    }

    // tag ids on one of our alliance's cells, from Shooter.closestGoal()
    // blue runs red's coordinates with the field turned 180 deg, so for blue the ends swap: the goal at
    // audienceGoalY is physically blue's far cell, and the one at farGoalY is blue's audience cell
    private int[] cellTags(Pose goal) {
        return cellTags(goal, alliance);
    }

    // same thing without a Robot, for tuners that build their own subsystems
    public static int[] cellTags(Pose goal, Alliance alliance) {
        boolean swap = alliance == Alliance.RED ? Shooter.swapRedCellTags : Shooter.swapBlueCellTags;
        boolean atAudienceY = (goal.y() == Shooter.audienceGoalY) != swap;

        if (alliance == Alliance.RED)
            return atAudienceY ? RED_AUDIENCE_TAGS : RED_FAR_TAGS;
        return atAudienceY ? BLUE_FAR_TAGS : BLUE_AUDIENCE_TAGS;
    }

    // true if the limelight can see at least one tag on the closest cell
    public boolean closestCellTagsVisible() {
        return anyVisible(closestCellTags());
    }

    // the hive has tipped if the closest cell's tags are gone. only means anything while the limelight
    // is on the tags pipeline and pointed at the goal (turret tracking), so it's false otherwise
    public boolean hiveTipped() {
        if (!limelight.onTagPipeline() || !turret.isTracking()) return false;
        return !closestCellTagsVisible();
    }

    // the back of the transfer stays off, it only runs in feed()
    public void intake() {
        transferLatch.close();
        intake.intakeOn();
        transfer.transferIntake();
    }


    public void feed() {
        //transferLatch.open();
        intake.intakeOn();
        transfer.transferOn();
    }

    public void reverseIntake() {
        intake.intakeReverse();
        transfer.transferReverse();
    }


    public void intakeOff() {
        intake.intakeOff();
        transfer.transferOff();
    }


    public void stopFeed() {
        intakeOff();
        transferLatch.close();
    }


    public double getLoopTimeMs() {
        return loopTime;
    }

    public double getLoopTimeHz() {
        return 1000 / loopTime;
    }
}
