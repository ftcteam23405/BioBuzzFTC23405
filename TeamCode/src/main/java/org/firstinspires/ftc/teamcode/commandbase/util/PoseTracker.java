package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.ArrayDeque;
import java.util.List;

// where odometry, the limelight and the filter each think the robot is, side by side, for checking the filter.
// NOTHING drives or aims off this yet: pedro still uses odometry and the turret still uses GoalAngleFilter
//
// the limelight pose here comes from the tags and the turret angle only, no odometry, so the two can be compared.
// the tags are on the hive, which tips, so the limelight's own field map can't be used. instead each tag is
// placed where it sits when its cell is up, and tags that don't look like their cell is up are skipped
@Configurable
@Config
public class PoseTracker {
    // MEASURE THESE TWO. an error in either shows up as the limelight robot being off by about that much
    // field center to the middle of a raised cell's 4 tags, along the floor (in). worked out from the hive's size
    public static double tagsFromCenter = 16;
    // turret pivot to the limelight lens, towards where the shooter points (in)
    public static double cameraForward = 0;

    // skip a tag if it's further than this (in) from where a raised cell's would be. a lowered cell's tags are. if
    // every tag gets skipped, check Limelight.tagHeightAboveCamera and raisedTagTilt
    public static double maxCellUpError = 12;

    private static final double FIELD_CENTER = 70.5;
    private static final long HISTORY_NANOS = 500_000_000L;

    private static class Sample {
        final long nanos;
        final Pose odometry;
        final double turretDegrees;

        Sample(long nanos, Pose odometry, double turretDegrees) {
            this.nanos = nanos;
            this.odometry = odometry;
            this.turretDegrees = turretDegrees;
        }
    }

    private final Alliance alliance;
    private final PoseFilter filter;
    private final ArrayDeque<Sample> history = new ArrayDeque<>(); // oldest first

    private Pose odometry, limelight, fused;
    private boolean newLimelight = false;
    private int tagsUsed = 0;
    private double cellUpError = Double.NaN;

    public PoseTracker(Alliance alliance, PoseFilter filter) {
        this.alliance = alliance;
        this.filter = filter;
    }

    // call every loop after the turret is read. captureNanos = when the limelight image was taken
    public void update(long now, Pose odometry, double turretDegrees,
                       boolean newFrame, List<Limelight.TagSight> tags, long captureNanos) {
        this.odometry = odometry;
        history.addLast(new Sample(now, odometry, turretDegrees));
        while (now - history.peekFirst().nanos > HISTORY_NANOS) history.removeFirst();

        newLimelight = false;
        if (newFrame) {
            // the image is old by now: use the turret angle from when it was taken, then add the driving since
            Sample then = at(captureNanos);
            Pose seen = fromTags(tags, then.turretDegrees);
            limelight = seen == null ? null : PoseMath.moveLike(seen, then.odometry, odometry);
            newLimelight = limelight != null;
        } else if (tags.isEmpty()) {
            limelight = null; // the limelight timed out, no tags in view
        }

        fused = filter.update(odometry, newLimelight ? limelight : null);
    }

    // the robot at a past time, between the two loops around it
    private Sample at(long nanos) {
        Sample before = null;
        for (Sample s : history) {
            if (s.nanos >= nanos) {
                if (before == null) return s;
                double t = (double) (nanos - before.nanos) / (s.nanos - before.nanos);
                Pose a = before.odometry, b = s.odometry;
                return new Sample(nanos,
                        new Pose(a.x() + t * (b.x() - a.x()), a.y() + t * (b.y() - a.y()),
                                a.heading() + t * PoseMath.wrap(b.heading() - a.heading())),
                        before.turretDegrees + t * (s.turretDegrees - before.turretDegrees));
            }
            before = s;
        }
        return before; // newer than the last loop
    }

    // average of what each usable tag says, null if none are usable
    private Pose fromTags(List<Limelight.TagSight> tags, double turretDegrees) {
        double x = 0, y = 0, cos = 0, sin = 0;
        tagsUsed = 0;
        cellUpError = Double.NaN;
        for (Limelight.TagSight tag : tags) {
            Pose cell = cellOf(tag.id);
            if (cell == null) continue;
            if (Double.isNaN(cellUpError) || tag.cellUpError < cellUpError) cellUpError = tag.cellUpError;
            if (tag.cellUpError > maxCellUpError) continue;

            Pose robot = fromTag(tag, cell, turretDegrees);
            x += robot.x();
            y += robot.y();
            cos += Math.cos(robot.heading());
            sin += Math.sin(robot.heading());
            tagsUsed++;
        }
        return tagsUsed == 0 ? null : new Pose(x / tagsUsed, y / tagsUsed, Math.atan2(sin, cos));
    }

    private static Pose fromTag(Limelight.TagSight tag, Pose cell, double turretDegrees) {
        // the tags face away from the field center. standing in front of them, "right" is +x at the low y cell
        // and -x at the high y one
        double out = cell.y() < FIELD_CENTER ? -1 : 1;
        double tagX = cell.x() + out * Limelight.goalOffset(tag.id);
        double tagY = FIELD_CENTER + out * tagsFromCenter;
        double cameraX = tagX - out * tag.cameraRight;
        double cameraY = tagY + out * tag.cameraOut;

        // the direction to the tag is known now, so how far off center it was gives the way the camera pointed
        double toTag = Math.atan2(tagY - cameraY, tagX - cameraX);
        double cameraHeading = toTag + Math.toRadians(tag.bearingRight);
        double heading = PoseMath.wrap(cameraHeading - Math.toRadians(turretDegrees + Turret.cameraYawOffset));

        Pose pivot = PoseMath.offset(new Pose(cameraX, cameraY, cameraHeading), -cameraForward, 0);
        return PoseMath.offset(pivot.withHeading(heading), -Turret.pivotForward, -Turret.pivotLeft);
    }

    // the goal whose cell has this tag, null if it isn't one of ours
    private Pose cellOf(int id) {
        for (double y : new double[] {Shooter.audienceGoalY, Shooter.farGoalY}) {
            Pose goal = new Pose(Shooter.goalX, y);
            for (int cellId : Robot.cellTags(goal, alliance)) {
                if (cellId == id) return goal;
            }
        }
        return null;
    }

    // call when the odometry is moved by hand
    public void reset() {
        history.clear();
        filter.reset();
        limelight = null;
        newLimelight = false;
    }

    // in AdvantageScope's 2D field, add these as robots / ghosts. Pose/Limelight is empty when no tag is usable
    public void log(RobotLogger log) {
        log.pose("Pose/Odometry", odometry);
        log.pose("Pose/Fused", fused);
        log.poseIfAny("Pose/Limelight", limelight);
        log.number("Pose/LimelightTagsUsed", limelight == null ? 0 : tagsUsed);
        log.number("Pose/LimelightCellUpError", cellUpError);
        log.number("Pose/LimelightToOdometryIn", limelight == null ? Double.NaN : limelight.distance(odometry));
        log.number("Pose/FusedToOdometryIn", fused.distance(odometry));
    }

    public Pose getOdometry() {
        return odometry;
    }

    // null when no usable tag is in view
    public Pose getLimelight() {
        return limelight;
    }

    // true only on the loop a new limelight pose came in
    public boolean hasNewLimelight() {
        return newLimelight;
    }

    public Pose getFused() {
        return fused;
    }

    // in, how far the best tag was from where a raised cell's would be on the last frame. NaN if none of ours were seen
    public double getCellUpError() {
        return cellUpError;
    }
}
