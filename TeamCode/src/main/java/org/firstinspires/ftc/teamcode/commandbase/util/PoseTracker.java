package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;

// where odometry, the limelight and the filter each think the robot is, side by side, for checking the filter.
// it's in every log, and live in AdvantageScope with LiveView on. NOTHING drives or aims off this yet: pedro still
// uses odometry and the turret still uses GoalAngleFilter
//
// the limelight is on the turret, so it goes: tags -> where the camera is and which way it points -> take off the
// turret angle -> robot. the turret angle is the one from when the image was taken. no odometry in it, so the two
// can be compared.
// the tags are on the hive, which tips, so each tag is placed where it sits when its cell is up, and tags that don't
// look like their cell is up are skipped
//
// MegaTag is the same idea with the limelight's own field map (pipeline 9). getBotpose() is the most accurate, but it's
// wrong if a lowered cell's tag is in the image (close to the hive). then this averages the raised tags' own positions
@Configurable
@Config
public class PoseTracker {
    // an error in either of these shows up as the limelight robot being off by about that much
    // how far out from the middle of the field the tags are along the floor (in), when their cell is up. worked out from
    // the game manual (TU15, figures 9-8, 9-9, 9-10 and 9-15): the middle of the tags is 14.27 along the hive from the
    // pivot and 1.36 below it, tilted 30 deg. the same math puts them 49.9 above the floor
    public static double fieldCenterToTagsInches = 13.0;
    // how far the limelight's lens is in front of the point the turret spins around (in), negative = behind it. measured
    // 90.57 mm. behind, because two robot logs (2026-12-27) come out 7 in too far from the hive with it in front
    public static double turretCenterToLimelightInches = -90.57 / 25.4;

    // skip a tag if its height is further than this (in) from a raised cell's. a lowered cell's tags are 14.3 lower, so
    // this is half of that. if every tag gets skipped, check Limelight.tagHeightAboveCamera and cameraPitchDegrees
    public static double maxTagPositionErrorInches = 7;

    private static final double FIELD_CENTER = 70.5;
    private static final long HISTORY_NANOS = 500_000_000L;

    // what log() needs from RobotLogger. separate because RobotLogger can't be made on a computer, for the tests
    public interface Log {
        void pose(String name, Pose pose);

        void poseIfAny(String name, Pose pose); // null = nothing there

        void number(String name, double value);

        void numbers(String name, double... values);
    }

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

    private Pose odometry, limelight, megaTag, fused;
    private double[] rawLoop, rawFrame; // what went into the last update(), for the log
    private int resets = 0;
    private boolean newLimelight = false, newMegaTag = false;
    private int tagsUsed = 0;
    private double tagPositionError = Double.NaN;

    public PoseTracker(Alliance alliance, PoseFilter filter) {
        this.alliance = alliance;
        this.filter = filter;
    }

    // call every loop after the turret is read. frame = the tags in a NEW limelight image, null if there isn't one.
    // tagsInView = the last image is still recent. captureNanos = when the image was taken
    public void update(long now, Pose odometry, double turretDegrees,
                       List<Limelight.TagReading> frame, boolean tagsInView, long captureNanos) {
        update(now, odometry, turretDegrees, frame, tagsInView, captureNanos, null);
    }

    // turretFromAllTags = Limelight.turretFromAllTags() for that image, null if there isn't one
    public void update(long now, Pose odometry, double turretDegrees,
                       List<Limelight.TagReading> frame, boolean tagsInView, long captureNanos, double[] turretFromAllTags) {
        this.odometry = odometry;
        rawLoop = new double[] {now / 1e9, odometry.x(), odometry.y(), odometry.heading(), turretDegrees,
                tagsInView ? 1 : 0, resets};
        rawFrame = frame == null ? null : pack(frame, captureNanos);

        history.addLast(new Sample(now, odometry, turretDegrees));
        while (now - history.peekFirst().nanos > HISTORY_NANOS) history.removeFirst();

        newLimelight = false;
        newMegaTag = false;
        if (frame != null) {
            // the image is old by now: use the turret angle from when it was taken, then add the driving since
            Sample then = at(captureNanos);
            Pose seen = fromTags(frame, then.turretDegrees);
            limelight = seen == null ? null : PoseMath.moveLike(seen, then.odometry, odometry);
            newLimelight = limelight != null;
            seen = fromFieldMap(frame, turretFromAllTags, then.turretDegrees);
            megaTag = seen == null ? null : PoseMath.moveLike(seen, then.odometry, odometry);
            newMegaTag = megaTag != null;
        } else if (!tagsInView) {
            limelight = null;
            megaTag = null;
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
    private Pose fromTags(List<Limelight.TagReading> tags, double turretDegrees) {
        List<Pose> robots = new ArrayList<>();
        tagPositionError = Double.NaN;
        for (Limelight.TagReading reading : tags) {
            Pose cell = cellOf(reading.id);
            if (cell == null) continue;
            Limelight.CameraFromTag tag = Limelight.sight(reading);
            if (Double.isNaN(tagPositionError) || tag.tagPositionError < tagPositionError) tagPositionError = tag.tagPositionError;
            if (tag.tagPositionError > maxTagPositionErrorInches) continue;

            robots.add(fromTag(tag, cell, turretDegrees));
        }
        tagsUsed = robots.size();
        return average(robots);
    }

    // same, but from the limelight's field map. both alliances' tags count, the map has all 16
    private Pose fromFieldMap(List<Limelight.TagReading> tags, double[] turretFromAllTags, double turretDegrees) {
        List<Pose> robots = new ArrayList<>();
        boolean allRaised = true;
        for (Limelight.TagReading tag : tags) {
            Limelight.CameraFromTag seen = Limelight.sight(tag);
            if (seen.tagPositionError > maxTagPositionErrorInches) allRaised = false;
            else if (seen.mirrored) continue; // the limelight's position from this tag is wrong
            else if (tag.turretOnField != null) robots.add(fromTurretOnField(tag.turretOnField, turretDegrees));
        }
        // with one tag, the whole image is only as good as that tag
        if (tags.size() == 1 && robots.isEmpty()) return null;
        if (allRaised && turretFromAllTags != null) return fromTurretOnField(turretFromAllTags, turretDegrees);
        return average(robots);
    }

    private Pose fromTurretOnField(double[] turret, double turretDegrees) {
        return fromTurret(PoseMath.fromField(turret[0], turret[1], turret[2], alliance), turretDegrees);
    }

    // null if there are none
    private static Pose average(List<Pose> poses) {
        if (poses.isEmpty()) return null;
        double x = 0, y = 0, cos = 0, sin = 0;
        for (Pose pose : poses) {
            x += pose.x();
            y += pose.y();
            cos += Math.cos(pose.heading());
            sin += Math.sin(pose.heading());
        }
        return new Pose(x / poses.size(), y / poses.size(), Math.atan2(sin, cos));
    }

    private static Pose fromTag(Limelight.CameraFromTag tag, Pose cell, double turretDegrees) {
        // the tags face away from the field center. standing in front of them, "right" is +x at the low y cell
        // and -x at the high y one
        double out = cell.y() < FIELD_CENTER ? -1 : 1;
        double tagX = cell.x() + out * Limelight.goalOffset(tag.id);
        double tagY = FIELD_CENTER + out * fieldCenterToTagsInches;
        double cameraX = tagX - out * tag.cameraRight;
        double cameraY = tagY + out * tag.cameraOut;

        // the direction to the tag is known now, so how far off center it was gives the way the camera pointed
        double toTag = Math.atan2(tagY - cameraY, tagX - cameraX);
        double cameraHeading = toTag + Math.toRadians(tag.bearingRight);
        return fromTurret(PoseMath.offset(new Pose(cameraX, cameraY, cameraHeading), -turretCenterToLimelightInches, 0),
                turretDegrees);
    }

    // turret = its center on the field, with the heading the camera points
    private static Pose fromTurret(Pose turret, double turretDegrees) {
        double heading = PoseMath.wrap(turret.heading() - Math.toRadians(turretDegrees + Turret.cameraYawOffset));
        return PoseMath.offset(turret.withHeading(heading), -Turret.pivotForward, -Turret.pivotLeft);
    }

    // the goal whose cell has this tag, either alliance's, in our coordinates. null if it isn't a hive tag
    private Pose cellOf(int id) {
        for (double y : new double[] {Shooter.audienceGoalY, Shooter.farGoalY}) {
            Pose goal = new Pose(Shooter.goalX, y);
            for (int cellId : Robot.cellTags(goal, alliance)) {
                if (cellId == id) return goal;
            }
            // the other alliance's coordinates are ours with the field turned 180 deg
            for (int cellId : Robot.cellTags(goal, alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED)) {
                if (cellId == id) return new Pose(2 * FIELD_CENTER - goal.x(), 2 * FIELD_CENTER - goal.y());
            }
        }
        return null;
    }

    private static double[] pack(List<Limelight.TagReading> frame, long captureNanos) {
        double[] raw = new double[1 + 6 * frame.size()];
        int i = 0;
        raw[i++] = captureNanos / 1e9;
        for (Limelight.TagReading tag : frame) {
            raw[i++] = tag.id;
            raw[i++] = tag.x;
            raw[i++] = tag.y;
            raw[i++] = tag.z;
            raw[i++] = tag.tx;
            raw[i++] = tag.ty;
        }
        return raw;
    }

    // puts one loop out of a log back in: the Raw/Limelight from that loop (null if none), then its Raw/OdometryAndTurret
    public void replay(double[] rawFrame, double[] rawLoop) {
        if ((int) rawLoop[6] != resets) {
            reset();
            resets = (int) rawLoop[6];
        }
        List<Limelight.TagReading> frame = null;
        if (rawFrame != null) {
            frame = new ArrayList<>();
            for (int i = 1; i + 5 < rawFrame.length; i += 6) {
                frame.add(new Limelight.TagReading((int) rawFrame[i], rawFrame[i + 1], rawFrame[i + 2],
                        rawFrame[i + 3], rawFrame[i + 4], rawFrame[i + 5]));
            }
        }
        update(Math.round(rawLoop[0] * 1e9), new Pose(rawLoop[1], rawLoop[2], rawLoop[3]), rawLoop[4],
                frame, rawLoop[5] != 0, rawFrame == null ? 0 : Math.round(rawFrame[0] * 1e9));
    }

    // call when the odometry is moved by hand
    public void reset() {
        resets++;
        history.clear();
        filter.reset();
        limelight = null;
        newLimelight = false;
        megaTag = null;
        newMegaTag = false;
    }

    // in AdvantageScope's 2D field, add these as robots / ghosts. Pose/Limelight is empty when no tag is usable
    public void log(Log log) {
        log.pose("Pose/Odometry", odometry);
        log.pose("Pose/Fused", fused);
        log.poseIfAny("Pose/Limelight", limelight);
        log.poseIfAny("Pose/MegaTag", megaTag);
        // everything update() was given, untouched, so the run can go through another filter later (PoseReplay).
        // Raw/Limelight: image time (s), then id, x, y, z, tx, ty for each tag. only when there's a new image
        // Raw/OdometryAndTurret: time (s), odometry x, y, heading (rad), turret deg, tags in view, times the pose was reset
        if (rawFrame != null) log.numbers("Raw/Limelight", rawFrame);
        log.numbers("Raw/OdometryAndTurret", rawLoop);

        log.number("Pose/LimelightTagsUsed", limelight == null ? 0 : tagsUsed);
        log.number("Pose/TagPositionErrorIn", tagPositionError);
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

    // null when no usable tag is in view, or the limelight isn't on the MegaTag pipeline
    public Pose getMegaTag() {
        return megaTag;
    }

    // true only on the loop a new MegaTag pose came in
    public boolean hasNewMegaTag() {
        return newMegaTag;
    }

    public Pose getFused() {
        return fused;
    }

    // in, how far the best tag was from where a raised cell's would be on the last frame. NaN if none of ours were seen
    public double getTagPositionError() {
        return tagPositionError;
    }
}
