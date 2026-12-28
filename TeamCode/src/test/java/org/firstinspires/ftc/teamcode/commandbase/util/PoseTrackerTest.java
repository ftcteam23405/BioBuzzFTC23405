package org.firstinspires.ftc.teamcode.commandbase.util;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Random;

// checks the limelight robot position against a made up camera on a made up turret. the camera here is plain 3d
// geometry, written separately from the robot code's shortcuts, so the two can't share a mistake
public class PoseTrackerTest {
    private static final double CAMERA_HEIGHT = 14;
    private static final double TAG_HEIGHT = Limelight.tagHeightAboveCamera; // above the camera, cell up
    private static final double MS = 1e6;

    private final Random random = new Random(1);
    private final double turretCenterToLimelight = PoseTracker.turretCenterToLimelightInches;

    private final double cameraPitch = Limelight.cameraPitchDegrees;

    // flatter than the real one, so more tags are in view, and both cells' more often
    @Before
    public void flatterCamera() {
        Limelight.cameraPitchDegrees = 20;
    }

    @After
    public void restore() {
        Limelight.cameraPitchDegrees = cameraPitch;
        PoseTracker.turretCenterToLimelightInches = turretCenterToLimelight;
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    // every tag on raised cells the camera sees, with the turret at turretDegrees
    static List<Limelight.TagReading> see(Pose robot, double turretDegrees, Alliance alliance) {
        return see(robot, turretDegrees, alliance, Double.NaN);
    }

    // same, but the cell at loweredGoalY is down like on the real hive. NaN = both up
    static List<Limelight.TagReading> see(Pose robot, double turretDegrees, Alliance alliance, double loweredGoalY) {
        List<Limelight.TagReading> seen = new ArrayList<>();
        double h = robot.heading(), a = h + Math.toRadians(turretDegrees + Turret.cameraYawOffset);
        double[] camera = {
                robot.x() + Turret.pivotForward * Math.cos(h) - Turret.pivotLeft * Math.sin(h)
                        + PoseTracker.turretCenterToLimelightInches * Math.cos(a),
                robot.y() + Turret.pivotForward * Math.sin(h) + Turret.pivotLeft * Math.cos(h)
                        + PoseTracker.turretCenterToLimelightInches * Math.sin(a),
                CAMERA_HEIGHT};
        double cp = Math.cos(Math.toRadians(Limelight.cameraPitchDegrees)), sp = Math.sin(Math.toRadians(Limelight.cameraPitchDegrees));
        double[] ahead = {Math.cos(a) * cp, Math.sin(a) * cp, sp};
        double[] right = {Math.sin(a), -Math.cos(a), 0};
        double[] up = {-Math.cos(a) * sp, -Math.sin(a) * sp, cp};

        for (double goalY : new double[] {Shooter.audienceGoalY, Shooter.farGoalY}) {
            double out = goalY < 70.5 ? -1 : 1;
            boolean lowered = goalY == loweredGoalY;
            double tilt = Math.toRadians(lowered ? -30 : 30);
            double[] tagRight = {-out, 0, 0};
            double[] tagUp = {0, out * Math.cos(tilt), Math.sin(tilt)};
            double[] tagFace = {0, out * Math.sin(tilt), -Math.cos(tilt)};
            for (int id : Robot.cellTags(new Pose(Shooter.goalX, goalY), alliance)) {
                double[] toCamera = {
                        camera[0] - (Shooter.goalX + out * Limelight.goalOffset(id)),
                        camera[1] - (70.5 + out * (lowered ? 11.7 : PoseTracker.fieldCenterToTagsInches)),
                        camera[2] - (CAMERA_HEIGHT + TAG_HEIGHT - (lowered ? 14.3 : 0))};
                double x = -dot(toCamera, right), y = -dot(toCamera, up), z = -dot(toCamera, ahead);
                double off = dot(toCamera, tagFace);
                if (off <= 0 || z <= 0 || Math.abs(x / z) > Math.tan(Math.toRadians(27))
                        || Math.abs(y / z) > Math.tan(Math.toRadians(21))) continue;
                if (Math.abs(toCamera[1]) < Limelight.minGroundDepth) continue; // Limelight drops these too
                seen.add(new Limelight.TagReading(id, dot(toCamera, tagRight), -dot(toCamera, tagUp), -off,
                        Math.toDegrees(Math.atan(x / z)), Math.toDegrees(Math.atan(y / z))));
            }
        }
        return seen;
    }

    // turret angle that points at the nearer goal
    private static double aim(Pose robot) {
        return Turret.angleTo(robot, new Pose(Shooter.goalX, robot.y() < 70.5 ? Shooter.audienceGoalY : Shooter.farGoalY));
    }

    private static void assertPose(String message, Pose expected, Pose actual, double inches, double degrees) {
        assertNotNull(message, actual);
        assertEquals(message, 0, expected.distance(actual), inches);
        assertEquals(message, 0, Math.toDegrees(PoseMath.wrap(expected.heading() - actual.heading())), degrees);
    }

    @Test
    public void bothAlliancesOnAdvantageScopesField() {
        // the goal at the audience end for red, and the same numbers for blue, which is blue's far cell
        Pose goal = new Pose(Shooter.goalX, Shooter.audienceGoalY, 0);
        double toAudience = 20.5 * 0.0254, toBlue = 13 * 0.0254;

        double[] red = PoseMath.onField(goal, Alliance.RED);
        assertEquals(toAudience, red[0], 1e-9);
        assertEquals(-toBlue, red[1], 1e-9);
        assertEquals(Math.PI / 2, red[2], 1e-9); // facing away from red's wall is toward blue

        double[] blue = PoseMath.onField(goal, Alliance.BLUE);
        assertEquals(-toAudience, blue[0], 1e-9);
        assertEquals(toBlue, blue[1], 1e-9);
        assertEquals(-1, Math.sin(blue[2]), 1e-9); // toward red
    }

    @Test
    public void cellTagsMatchTheGameManual() {
        // blue's coordinates are turned 180 deg, so its goal at audienceGoalY is really its far cell
        Pose low = new Pose(Shooter.goalX, Shooter.audienceGoalY), high = new Pose(Shooter.goalX, Shooter.farGoalY);
        assertEquals("[34, 35, 36, 37]", Arrays.toString(Robot.cellTags(low, Alliance.RED)));
        assertEquals("[30, 31, 32, 33]", Arrays.toString(Robot.cellTags(high, Alliance.RED)));
        assertEquals("[42, 43, 44, 45]", Arrays.toString(Robot.cellTags(low, Alliance.BLUE)));
        assertEquals("[38, 39, 40, 41]", Arrays.toString(Robot.cellTags(high, Alliance.BLUE)));
    }

    @Test
    public void picksTheRaisedCellWhenBothAreInView() {
        double setting = Limelight.tagHeightAboveCamera;
        int both = 0, wrong = 0, wrongWithRightSetting = 0;
        try {
            for (double heightOff : new double[] {-6, 0, 6}) { // the setting hasn't been measured, so it can be off
                Limelight.tagHeightAboveCamera = TAG_HEIGHT + heightOff;
                for (Alliance alliance : Alliance.values()) {
                    for (double up : new double[] {Shooter.audienceGoalY, Shooter.farGoalY}) {
                        double down = up == Shooter.farGoalY ? Shooter.audienceGoalY : Shooter.farGoalY;
                        Pose upGoal = new Pose(Shooter.goalX, up);
                        for (double x = 10; x <= 131; x += 11) {
                            for (double y = 10; y <= 131; y += 11) {
                                Pose robot = new Pose(x, y, 0);
                                List<Limelight.TagReading> seen = new ArrayList<>();
                                for (Limelight.TagReading t : see(robot, Turret.angleTo(robot, upGoal), alliance, down)) {
                                    seen.add(new Limelight.TagReading(t.id, t.x + random.nextGaussian(),
                                            t.y + 2 * random.nextGaussian(), t.z + 2 * random.nextGaussian(), t.tx, t.ty));
                                }
                                boolean upSeen = has(seen, Robot.cellTags(upGoal, alliance));
                                boolean downSeen = has(seen, Robot.cellTags(new Pose(Shooter.goalX, down), alliance));
                                Pose picked = Robot.visibleGoal(seen, alliance);
                                if (!upSeen && !downSeen) assertNull(picked);
                                else if (!upSeen || !downSeen) assertEquals(upSeen ? up : down, picked.y(), 0);
                                else {
                                    both++;
                                    if (picked.y() != up) {
                                        wrong++;
                                        if (heightOff == 0) wrongWithRightSetting++;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        } finally {
            Limelight.tagHeightAboveCamera = setting;
        }
        System.out.println("both cells in view " + both + " times, wrong cell " + wrong);
        assertTrue(both > 100);
        assertEquals(0, wrongWithRightSetting);
        // 6 in off only fools it from beside the hive, where the tags are nearly edge-on
        assertTrue(wrong < 0.05 * both);
    }

    // whichever cell the turret turns to first, it has to end up at the raised one. not from the field center: the camera
    // points up 34 deg, so right under the hive the tags are above the picture
    @Test
    public void findsTheRaisedCell() {
        Limelight.cameraPitchDegrees = 34; // the real one
        Pose audience = new Pose(Shooter.goalX, Shooter.audienceGoalY), far = new Pose(Shooter.goalX, Shooter.farGoalY);
        for (Alliance alliance : Alliance.values()) {
            for (Pose up : new Pose[] {audience, far}) {
                Pose down = up == far ? audience : far;
                for (Pose first : new Pose[] {audience, far}) {
                    Pose robot = new Pose(Shooter.goalX, up == audience ? 10 : 131, 0); // the raised cell's side, both cells' tags face it
                    Pose found = Robot.raisedGoal(see(robot, Turret.angleTo(robot, first), alliance, down.y()), alliance);
                    assertNotNull(alliance + " no tags toward " + first, found);
                    assertEquals(up.y(), found.y(), 0);
                }
            }
        }
        assertNull(Robot.raisedGoal(Collections.emptyList(), Alliance.RED));
    }

    // close to the hive a lowered tag's lean looks like a raised one's, so this has to go by how high it is. the distance
    // is off by 3% and the lean by a few deg, like a real camera's
    @Test
    public void tellsRaisedFromLoweredEverywhere() {
        Limelight.cameraPitchDegrees = 34;
        int raised = 0, lowered = 0;
        Pose audience = new Pose(Shooter.goalX, Shooter.audienceGoalY), far = new Pose(Shooter.goalX, Shooter.farGoalY);
        for (int i = 0; i < 20000; i++) {
            Pose robot = new Pose(8 + 125 * random.nextDouble(), 8 + 125 * random.nextDouble(), 0);
            Pose target = random.nextBoolean() ? audience : far;
            for (Limelight.TagReading t : see(robot, Turret.angleTo(robot, target), Alliance.RED, far.y())) {
                double scale = 1 + 0.03 * random.nextGaussian(), lean = Math.toRadians(4 * random.nextGaussian());
                Limelight.TagReading noisy = new Limelight.TagReading(t.id, t.x * scale,
                        scale * (t.y * Math.cos(lean) - t.z * Math.sin(lean)),
                        scale * (t.y * Math.sin(lean) + t.z * Math.cos(lean)), t.tx, t.ty);
                boolean isUp = has(Collections.singletonList(t), Robot.cellTags(audience, Alliance.RED));
                double error = Limelight.sight(noisy).tagPositionError;
                assertEquals(robot + " tag " + t.id + " error " + error, isUp, error <= PoseTracker.maxTagPositionErrorInches);
                if (isUp) raised++;
                else lowered++;
            }
        }
        assertTrue(raised + " raised, " + lowered + " lowered", raised > 1000 && lowered > 1000);
    }

    private static boolean has(List<Limelight.TagReading> tags, int[] cell) {
        for (Limelight.TagReading tag : tags) {
            for (int id : cell) if (tag.id == id) return true;
        }
        return false;
    }

    @Test
    public void rightAtEveryTurretAngle() {
        PoseTracker.turretCenterToLimelightInches = 5;
        for (Alliance alliance : Alliance.values()) {
            int[] tested = new int[12]; // per 30 deg of turret
            for (int i = 0; i < 20000; i++) {
                Pose robot = new Pose(8 + 125 * random.nextDouble(), 8 + 125 * random.nextDouble(),
                        2 * Math.PI * random.nextDouble());
                double turret = GoalAngleFilter.wrap(aim(robot) + 8 * random.nextGaussian());
                List<Limelight.TagReading> tags = see(robot, turret, alliance);
                if (tags.isEmpty()) continue;

                PoseTracker tracker = new PoseTracker(alliance, new ComplementaryPoseFilter());
                tracker.update((long) 1e9, new Pose(0, 0, 0), turret, tags, true, (long) 1e9);
                assertPose(robot + " turret " + turret, robot, tracker.getLimelight(), 1e-6, 1e-6);
                tested[(int) Math.min(11, (turret + 180) / 30)]++;
            }
            for (int n : tested) assertTrue("not every turret angle got tested", n > 200);
        }
    }

    @Test
    public void fieldCenterCoordinatesToPedro() {
        // 50 in toward the audience, 10 in toward blue, facing the far side
        assertPose("red", new Pose(80.5, 20.5, Math.PI / 2), PoseMath.fromField(50, 10, Math.PI, Alliance.RED), 1e-9, 1e-9);
        assertPose("blue", new Pose(60.5, 120.5, -Math.PI / 2), PoseMath.fromField(50, 10, Math.PI, Alliance.BLUE), 1e-9, 1e-9);
    }

    // what the limelight sends for a robot in front of a raised cell, with the lowered cell's tags in the same image.
    // the lowered ones come with a position 30 in off, like the field map gives them, and so does the position from the
    // whole image. with only raised tags in it, that one is right and the single tags are 2 in off
    @Test
    public void megaTagOnlyUsesTheRaisedCell() {
        int bothInView = 0, raisedOnly = 0;
        for (Alliance alliance : Alliance.values()) {
            for (double up : new double[] {Shooter.audienceGoalY, Shooter.farGoalY}) {
                double down = up == Shooter.farGoalY ? Shooter.audienceGoalY : Shooter.farGoalY;
                int[] raised = Robot.cellTags(new Pose(Shooter.goalX, up), alliance);
                for (int i = 0; i < 500; i++) {
                    Pose robot = new Pose(20 + 80 * random.nextDouble(), up < 70.5 ? 8 + 25 * random.nextDouble()
                            : 133 - 25 * random.nextDouble(), 2 * Math.PI * random.nextDouble());
                    double turretDegrees = Turret.angleTo(robot, new Pose(Shooter.goalX, up));
                    Pose turret = PoseMath.offset(robot, Turret.pivotForward, Turret.pivotLeft);
                    double[] onField = PoseMath.onField(
                            turret.withHeading(robot.heading() + Math.toRadians(turretDegrees + Turret.cameraYawOffset)), alliance);

                    List<Limelight.TagReading> tags = new ArrayList<>();
                    boolean upSeen = false, downSeen = false;
                    List<Limelight.TagReading> seen = see(robot, turretDegrees, alliance, down);
                    // half the time the lowered cell is out of the picture, like it usually is from further back
                    if (i % 2 == 0) seen.removeIf(t -> !has(Collections.singletonList(t), raised));
                    for (Limelight.TagReading t : seen) downSeen |= !has(Collections.singletonList(t), raised);
                    for (Limelight.TagReading t : seen) {
                        boolean isUp = has(Collections.singletonList(t), raised);
                        upSeen |= isUp;
                        double off = !isUp ? 30 : downSeen ? 0 : 2;
                        tags.add(new Limelight.TagReading(t.id, t.x, t.y, t.z, t.tx, t.ty,
                                new double[] {onField[0] / 0.0254 + off, onField[1] / 0.0254, onField[2]}));
                    }
                    if (tags.isEmpty()) continue;

                    PoseTracker tracker = new PoseTracker(alliance, new ComplementaryPoseFilter());
                    tracker.update((long) 1e9, new Pose(0, 0, 0), turretDegrees, tags, true, (long) 1e9,
                            new double[] {onField[0] / 0.0254 + (downSeen ? 30 : 0), onField[1] / 0.0254, onField[2]});
                    if (!upSeen) {
                        assertNull(tracker.getMegaTag());
                        continue;
                    }
                    assertPose(alliance + " " + robot, robot, tracker.getMegaTag(), 1e-6, 1e-6);
                    if (downSeen) bothInView++;
                    else raisedOnly++;
                }
            }
        }
        assertTrue("both cells in view only " + bothInView + " times", bothInView > 200);
        assertTrue("only the raised cell in view only " + raisedOnly + " times", raisedOnly > 20);
    }

    @Test
    public void noMegaTagWithoutTheFieldMap() {
        Pose robot = new Pose(57.5, 8, 0);
        PoseTracker tracker = new PoseTracker(Alliance.RED, new ComplementaryPoseFilter());
        tracker.update((long) 1e9, robot, aim(robot), see(robot, aim(robot), Alliance.RED), true, (long) 1e9);
        assertNotNull(tracker.getLimelight());
        assertNull(tracker.getMegaTag());
    }

    // the same robot, seen by the other alliance's tags. its coordinates are ours with the field turned 180 deg
    @Test
    public void otherAlliancesTagsGiveTheSamePosition() {
        int tested = 0;
        for (Alliance alliance : Alliance.values()) {
            Alliance other = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            for (int i = 0; i < 2000; i++) {
                Pose theirs = new Pose(8 + 125 * random.nextDouble(), 8 + 125 * random.nextDouble(),
                        2 * Math.PI * random.nextDouble());
                double turret = aim(theirs);
                List<Limelight.TagReading> tags = see(theirs, turret, other);
                if (tags.isEmpty()) continue;
                Pose ours = new Pose(141 - theirs.x(), 141 - theirs.y(), theirs.heading() + Math.PI);
                PoseTracker tracker = new PoseTracker(alliance, new ComplementaryPoseFilter());
                tracker.update((long) 1e9, new Pose(0, 0, 0), turret, tags, true, (long) 1e9);
                assertPose(ours.toString(), ours, tracker.getLimelight(), 1e-6, 1e-6);
                tested++;
            }
        }
        assertTrue("only " + tested, tested > 500);
    }

    // the limelight sometimes flips the signs of x and y. seen from 50 in out the position still has to come out right,
    // and MegaTag has to skip a single tag like that
    @Test
    public void mirroredTagsGiveTheSamePosition() {
        Limelight.cameraPitchDegrees = 34; // the real one
        int tested = 0;
        for (int i = 0; i < 2000; i++) {
            Pose robot = new Pose(35 + 45 * random.nextDouble(), 5 + 15 * random.nextDouble(), 2 * Math.PI * random.nextDouble());
            double turret = aim(robot);
            for (Limelight.TagReading t : see(robot, turret, Alliance.RED)) {
                if (Math.abs(t.y) < 5) continue; // almost no lean, nothing to tell the two apart by
                Limelight.TagReading mirrored = new Limelight.TagReading(t.id, -t.x, -t.y, t.z, t.tx, t.ty, new double[] {0, 0, 0});
                PoseTracker tracker = new PoseTracker(Alliance.RED, new ComplementaryPoseFilter());
                tracker.update((long) 1e9, new Pose(0, 0, 0), turret, Collections.singletonList(mirrored), true, (long) 1e9,
                        new double[] {0, 0, 0});
                assertPose(robot.toString(), robot, tracker.getLimelight(), 1e-6, 1e-6);
                assertNull(tracker.getMegaTag());
                tested++;
            }
        }
        assertTrue("only " + tested, tested > 500);
    }

    // turret swinging, robot driving and turning, and the image is 60 ms old by the time it's used
    @Test
    public void rightWhileTheTurretMoves() {
        PoseTracker.turretCenterToLimelightInches = 5;
        PoseTracker tracker = new PoseTracker(Alliance.RED, new ComplementaryPoseFilter());
        int checked = 0;
        for (int i = 0; i < 500; i++) {
            double t = i * 0.02, then = t - 0.06;
            List<Limelight.TagReading> tags = i < 5 ? Collections.emptyList() : see(moving(then), swing(then), Alliance.RED);
            tracker.update((long) (1e9 + t * 1e9), moving(t), swing(t), tags.isEmpty() ? null : tags, !tags.isEmpty(),
                    (long) (1e9 + then * 1e9));
            if (!tracker.hasNewLimelight()) continue;
            assertPose("at " + t, moving(t), tracker.getLimelight(), 0.1, 0.2);
            checked++;
        }
        assertTrue("only saw tags " + checked + " times", checked > 100);
    }

    private static Pose moving(double t) {
        return new Pose(50 + 10 * Math.sin(t), 12 + 4 * Math.cos(t), 0.5 * Math.sin(2 * t));
    }

    private static double swing(double t) {
        return aim(moving(t)) + 20 * Math.sin(5 * t); // up to 100 deg/s on top of tracking
    }

    // RobotLogger without the robot
    private static PoseTracker.Log logTo(WpiLogWriter writer, Alliance alliance) {
        return new PoseTracker.Log() {
            @Override
            public void pose(String name, Pose pose) {
                double[] p = PoseMath.onField(pose, alliance);
                writer.pose(name, p[0], p[1], p[2]);
            }

            @Override
            public void poseIfAny(String name, Pose pose) {
                writer.poseIfAny(name, pose == null ? null : PoseMath.onField(pose, alliance));
            }

            @Override
            public void number(String name, double value) {
                writer.number(name, value);
            }

            @Override
            public void numbers(String name, double... values) {
                writer.numbers(name, values);
            }
        };
    }

    // writes a log the way the robot does, then runs it back through the same filter: has to end up the same
    @Test
    public void replayMatchesTheRobot() {
        for (Alliance alliance : Alliance.values()) {
            ByteArrayOutputStream file = new ByteArrayOutputStream();
            WpiLogWriter writer = new WpiLogWriter(file);
            PoseTracker.Log log = logTo(writer, alliance);
            writer.text("Info/Alliance", alliance.toString());

            PoseTracker tracker = new PoseTracker(alliance, new ComplementaryPoseFilter());
            Pose knownPoint = new Pose(56.5, 7.5, 0), drifted = new Pose(59.5, 11.5, 0); // 5 in off
            for (int i = 0; i < 400; i++) {
                if (i == 100) tracker.reset();
                boolean frame = i % 3 == 0, measuring = i >= 300 && i < 350;
                long now = (long) (1e9 + i * 20 * MS);
                double turret = aim(knownPoint);
                tracker.update(now, drifted, turret, frame ? see(knownPoint, turret, alliance) : null, true,
                        (long) (now - 40 * MS));
                tracker.log(log);
                log.pose("Pose/KnownPoint", knownPoint);
                writer.bool("KnownPoint/Measuring", measuring);
            }
            writer.close();

            PoseReplay.Result result = PoseReplay.run(file.toByteArray(),
                    Collections.singletonMap("Same", new ComplementaryPoseFilter()));
            assertEquals(400, result.loops);
            assertPose("replayed", tracker.getFused(), result.last.get("Same"), 1e-9, 1e-9);
            assertEquals(5, result.inches.get("Odometry").get(0), 1e-6);
            assertEquals(0, result.inches.get("Limelight").get(0), 1e-6);
            assertTrue(result.inches.get("Same").get(0) < 0.5);
        }
    }

    // the robot can lose power at any byte
    @Test
    public void replaysALogThatWasCutOff() {
        ByteArrayOutputStream file = new ByteArrayOutputStream();
        WpiLogWriter writer = new WpiLogWriter(file);
        for (int i = 0; i < 3; i++) writer.numbers("Raw/OdometryAndTurret", 1 + i * 0.02, 50, 12, 0, 0, 0, 0);
        writer.close();
        byte[] whole = file.toByteArray();
        int lastRecord = 17 + 7 * 8;
        for (int cut = 1; cut <= lastRecord; cut++) {
            PoseReplay.Result result = PoseReplay.run(Arrays.copyOf(whole, whole.length - cut),
                    Collections.singletonMap("Same", new ComplementaryPoseFilter()));
            assertEquals("cut " + cut + " bytes", 2, result.loops);
        }
    }
}
