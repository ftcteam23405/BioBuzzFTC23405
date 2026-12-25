package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.PoseMath;

import java.util.ArrayDeque;
import java.util.Locale;

// how far off are odometry, the limelight and the filter? put the robot on a point you know, pick that point, and
// press a: "I'm here". it compares all three to the point. saying "I'm here" does NOT move the pose, or it would
// hide the drift you're measuring. start does move it, if you want a fresh start
//
// watch it live in AdvantageScope with LiveView on, or open the log after. PoseReplay runs the log through other filters
//
// init:    dpad left / right = blue / red, dpad up / down = the point the robot is starting on
// running: sticks = drive, dpad up / down = pick a point, a = I'm here (hold still 1 s),
//          start = reset the odometry to the point, y = turret tracking on / off
//
// the limelight is on the turret, so turn the turret to see the tags: by hand, or with y
@Configurable
@TeleOp
public class PoseFilterTest extends OpMode {
    public static double measureSeconds = 1;

    private static class Point {
        final String name;
        final Pose pose;

        Point(String name, double x, double y, double headingDegrees) {
            this.name = String.format(Locale.US, "%s (%.1f, %.1f, %.0f deg)", name, x, y, headingDegrees);
            this.pose = new Pose(x, y, Math.toRadians(headingDegrees));
        }
    }

    // points you can put the robot on exactly. same coordinates as the autos: inches, robot center.
    // add your own here, the more spread out over the field the better
    private static final Point[] POINTS = {
            new Point("Corner reset", Robot.cornerX, Robot.cornerY, Robot.cornerHeadingDeg),
            new Point("Close start", 56.5, 7.5, 0),
            new Point("Complementary start", 31, 132, -90),
            new Point("Park right start", 8, 80, 90),
    };

    private static final double MAX_SAFE_TURRET_DEGREES = 200;

    private static class Source {
        final String name;
        int spots = 0;
        double totalInches = 0, worstInches = 0;
        double x, y, heading; // error sums over the current measurement
        int samples;

        Source(String name) {
            this.name = name;
        }

        void clear() {
            x = y = heading = 0;
            samples = 0;
        }

        void add(Pose pose, Pose knownPoint) {
            x += pose.x() - knownPoint.x();
            y += pose.y() - knownPoint.y();
            heading += PoseMath.wrap(pose.heading() - knownPoint.heading());
            samples++;
        }
    }

    private final Source odometry = new Source("Odometry"), limelight = new Source("Limelight"), fused = new Source("Fused");
    private final Source[] sources = {odometry, limelight, fused};

    private Alliance alliance = Alliance.BLUE;
    private Robot robot;
    private int point = 0;
    private boolean measuring = false;
    private double measureStart = 0;
    private String turretNote = "";
    private final ArrayDeque<String> results = new ArrayDeque<>();

    @Override
    public void init() {
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed()) alliance = Alliance.BLUE;
        if (gamepad1.dpadRightWasPressed()) alliance = Alliance.RED;
        pickPoint();
        telemetry.addData("Alliance", alliance + " (dpad left / right)");
        telemetry.addData("Starting on", POINTS[point].name + " (dpad up / down)");
        telemetry.addLine("Point the shooter forward before pressing start");
        telemetry.update();
    }

    @Override
    public void start() {
        // made here instead of init() so the alliance picked during init sets the tag pipeline
        robot = new Robot(hardwareMap, alliance);
        robot.log.bool("DS:enabled", true); // the logger missed start, it didn't exist yet
        robot.setPose(POINTS[point].pose);
    }

    @Override
    public void loop() {
        robot.follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                robot.follower.pose().heading()));

        if (!measuring) controls();
        robot.periodic();

        // the point is always on the field view, so you can see where to go. it only counts while measuring
        robot.log.pose("Pose/KnownPoint", POINTS[point].pose);
        robot.log.bool("KnownPoint/Measuring", measuring);
        if (measuring) measure();

        showTelemetry();
    }

    private void pickPoint() {
        if (gamepad1.dpadUpWasPressed()) point = (point + 1) % POINTS.length;
        if (gamepad1.dpadDownWasPressed()) point = (point + POINTS.length - 1) % POINTS.length;
    }

    private void controls() {
        pickPoint();
        if (gamepad1.startWasPressed()) robot.setPose(POINTS[point].pose);
        if (gamepad1.yWasPressed()) toggleTurret();
        if (gamepad1.aWasPressed()) {
            measuring = true;
            measureStart = getRuntime();
            for (Source s : sources) s.clear();
        }
    }

    private void toggleTurret() {
        if (robot.turret.isTracking()) {
            robot.turret.stop();
            turretNote = "";
        } else if (turretTravelDegrees() > MAX_SAFE_TURRET_DEGREES) {
            turretNote = "won't track: its limits allow more than half a turn each way, which could pull the wires";
        } else {
            robot.turret.startTracking();
            turretNote = "";
        }
    }

    // furthest the turret's limits let it go from forward. asks for a target way past each end and reads back where
    // it got cut off. doesn't move it: the motor only gets power in periodic(), and this stops it again before that
    private double turretTravelDegrees() {
        robot.turret.setTargetDegrees(1e6);
        double left = robot.turret.getTargetDegrees();
        robot.turret.setTargetDegrees(-1e6);
        double right = robot.turret.getTargetDegrees();
        robot.turret.stop();
        return Math.max(left, -right);
    }

    private void measure() {
        Pose knownPoint = POINTS[point].pose;
        odometry.add(robot.poses.getOdometry(), knownPoint);
        fused.add(robot.poses.getFused(), knownPoint);
        if (robot.poses.hasNewLimelight()) limelight.add(robot.poses.getLimelight(), knownPoint);

        if (getRuntime() - measureStart < measureSeconds) return;

        StringBuilder line = new StringBuilder(POINTS[point].name);
        for (Source s : sources) {
            if (s.samples == 0) {
                line.append(String.format(Locale.US, " | %s: no tags", s.name));
                continue;
            }
            double inches = Math.hypot(s.x, s.y) / s.samples;
            double degrees = Math.toDegrees(s.heading / s.samples);
            s.spots++;
            s.totalInches += inches;
            s.worstInches = Math.max(s.worstInches, inches);
            line.append(String.format(Locale.US, " | %s: %.1f in, %+.1f deg", s.name, inches, degrees));
            robot.log.number("KnownPoint/" + s.name + "ErrorIn", inches);
            robot.log.number("KnownPoint/" + s.name + "ErrorDeg", degrees);
        }
        robot.log.text("KnownPoint/Result", line.toString());
        results.addFirst(line.toString());
        if (results.size() > 6) results.removeLast();
        measuring = false;
    }

    private void showTelemetry() {
        telemetry.addData(measuring ? "MEASURING, hold still" : "Point", POINTS[point].name);
        telemetry.addLine("dpad up / down = pick point, a = I'm here, start = reset odometry to it");
        telemetry.addData("Turret (y)", "%s, %.0f deg %s", robot.turret.isTracking() ? "tracking" : "off",
                robot.turret.getAngle(), turretNote);
        telemetry.addLine();

        show("Odometry", robot.poses.getOdometry());
        show("Limelight", robot.poses.getLimelight());
        show("Fused", robot.poses.getFused());
        telemetry.addData("Tag position error", "%.1f in (over 12 = cell is probably down)", robot.poses.getTagPositionError());
        telemetry.addLine();

        for (Source s : sources) {
            if (s.spots > 0)
                telemetry.addData(s.name + " error", "average %.1f in, worst %.1f in, %d points",
                        s.totalInches / s.spots, s.worstInches, s.spots);
        }
        for (String result : results) telemetry.addLine(result);
        telemetry.update();
    }

    private void show(String name, Pose pose) {
        if (pose == null) telemetry.addData(name, "no tags");
        else telemetry.addData(name, "(%.1f, %.1f) %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    @Override
    public void stop() {
        if (robot != null) robot.turret.stop(); // null if stopped during init
    }
}
