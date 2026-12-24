package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.PoseMath;

import java.util.ArrayDeque;
import java.util.Locale;

// checks odometry, the limelight and the pose filter against spots where we know exactly where the robot is.
// park with the robot's BACK LEFT corner on a tile corner and its sides along the seams, tell it which one, and it
// measures how far off each source is. everything also goes in the log to watch in AdvantageScope (Pose/ folder)
//
// before start: point the shooter forward by hand (the turret is off unless you turn tracking on),
//               dpad left = blue, dpad right = red
// dpad = move the spot one tile, bumpers = turn it 90 deg, start = set the odometry to the spot
// a = measure here (hold still 1 s), sticks = drive, y = turret tracking on / off
@Configurable
@Config
@TeleOp
public class PoseFilterTest extends OpMode {
    // robot's back / left side to the point odometry tracks (in). from the corner reset: 8.5 and 141 - 135
    public static double backToCenter = 8.5, leftToCenter = 6;
    public static double tileSize = 23.5; // 141 in between the walls / 6
    public static double measureSeconds = 1;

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

        void add(Pose pose, Pose truth) {
            x += pose.x() - truth.x();
            y += pose.y() - truth.y();
            heading += PoseMath.wrap(pose.heading() - truth.heading());
            samples++;
        }
    }

    private final Source odometry = new Source("Odometry"), limelight = new Source("Limelight"), fused = new Source("Fused");
    private final Source[] sources = {odometry, limelight, fused};

    private Alliance alliance = Alliance.BLUE;
    private Robot robot;
    private int column = 0, row = 6, headingDegrees = 0; // starts at the corner reset's spot
    private Pose measuring = null; // the true pose while a measurement is running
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
        telemetry.addData("Alliance", alliance + " (dpad left/right to change)");
        telemetry.addLine("Point the shooter forward before pressing start");
        telemetry.update();
    }

    @Override
    public void start() {
        // made here instead of init() so the alliance picked during init sets the tag pipeline
        robot = new Robot(hardwareMap, alliance);
        robot.log.bool("DS:enabled", true); // the logger missed start, it didn't exist yet
        robot.setPose(spot());
    }

    @Override
    public void loop() {
        robot.follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                robot.follower.pose().heading()));

        if (measuring == null) controls();
        robot.periodic();
        if (measuring != null) measure();

        robot.log.poseIfAny("Pose/Truth", measuring);
        showTelemetry();
    }

    private void controls() {
        if (gamepad1.dpadRightWasPressed()) column = Math.min(6, column + 1);
        if (gamepad1.dpadLeftWasPressed()) column = Math.max(0, column - 1);
        if (gamepad1.dpadUpWasPressed()) row = Math.min(6, row + 1);
        if (gamepad1.dpadDownWasPressed()) row = Math.max(0, row - 1);
        if (gamepad1.leftBumperWasPressed()) headingDegrees = (headingDegrees + 90) % 360;
        if (gamepad1.rightBumperWasPressed()) headingDegrees = (headingDegrees + 270) % 360;

        if (gamepad1.startWasPressed()) robot.setPose(spot());
        if (gamepad1.yWasPressed()) toggleTurret();

        if (gamepad1.aWasPressed()) {
            measuring = spot();
            measureStart = getRuntime();
            for (Source s : sources) s.clear();
        }
    }

    // where the robot's center is when its back left corner is on the picked tile corner
    private Pose spot() {
        Pose corner = new Pose(column * tileSize, row * tileSize, Math.toRadians(headingDegrees));
        return PoseMath.offset(corner, backToCenter, -leftToCenter);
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
        odometry.add(robot.poses.getOdometry(), measuring);
        fused.add(robot.poses.getFused(), measuring);
        if (robot.poses.hasNewLimelight()) limelight.add(robot.poses.getLimelight(), measuring);

        if (getRuntime() - measureStart < measureSeconds) return;

        StringBuilder line = new StringBuilder(spotName());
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
            line.append(String.format(Locale.US, " | %s: x %+.1f y %+.1f (%.1f in) %+.1f deg",
                    s.name, s.x / s.samples, s.y / s.samples, inches, degrees));
            robot.log.number("PoseError/" + s.name + "In", inches);
            robot.log.number("PoseError/" + s.name + "Deg", degrees);
        }
        robot.log.text("PoseError/Result", line.toString());
        results.addFirst(line.toString());
        if (results.size() > 6) results.removeLast();
        measuring = null;
    }

    private String spotName() {
        return String.format(Locale.US, "x %.1f y %.1f facing %d", column * tileSize, row * tileSize, headingDegrees);
    }

    private void showTelemetry() {
        telemetry.addData(measuring != null ? "MEASURING, hold still" : "Back left corner on", spotName());
        telemetry.addData("Turret", (robot.turret.isTracking() ? "tracking" : "off") + " " + turretNote);
        telemetry.addLine();

        show("Odometry", robot.poses.getOdometry());
        show("Limelight", robot.poses.getLimelight());
        show("Fused", robot.poses.getFused());
        telemetry.addData("Tag vs raised cell", "%.1f in off", robot.poses.getCellUpError());
        telemetry.addLine();

        for (Source s : sources) {
            if (s.spots > 0)
                telemetry.addData(s.name + " error", "average %.1f in, worst %.1f in, %d spots",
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
