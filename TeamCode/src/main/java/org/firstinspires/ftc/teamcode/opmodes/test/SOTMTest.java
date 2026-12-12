package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.GoalAngleFilter;

// SHOOT ON THE MOVE test. same driving / intake / shooting as Teleop, plus velocity compensation.
//
// the ball leaves with the robot's velocity added to it, so instead of the real goal we aim at a "virtual goal"
// moved back along the robot's motion: virtualGoal = goal - v_robot * flightTime. flightTime depends on the
// distance, which depends on the virtual goal, so it's iterated a few times (settles fast).
//
// the turret filter (GoalAngleFilter) and the shooter's pinpoint distance keep seeing the REAL goal so limelight
// corrections still work. the difference real -> virtual (from odometry) is added on top with turret.setAimOffset() and
// shooter.setDistanceOffset(). with SOTM off both offsets are 0 and this drives exactly like Teleop.
//
// gamepad1: drive, RT intake, LT reverse, RB feed, start reset heading, back reset pose (init),
//           dpad left = toggle SOTM on/off (compare the same run with and without)
// gamepad2: RT toggle shooter tracking, B shooter off, back turret kill switch, X turret tracking
//
// tuning order:
// 1. push the robot by hand with SOTM on, check "v field" signs match the pedro axes (if they look rotated
//    with heading, flip velocityRobotFrame), and that the aim offset points BEHIND the direction of travel
// 2. strafe past the goal at a steady speed. balls land behind the direction of travel -> raise flight time,
//    ahead -> lower it (tofScale is the quick knob, tofBase / tofPerInch once it's close)
// 3. drive straight at / away from the goal. short / long -> tofScale again, then the shooter table
// 4. maxShootSpeed: feeding is blocked above this so bad shots don't waste balls (0 = no limit)
@Config
@Configurable
@TeleOp(name = "SOTMTest", group = "test")
public class SOTMTest extends OpMode {

    public static boolean red = true;           // alliance, change before init
    public static boolean sotmEnabled = true;   // also toggled with gamepad1 dpad left

    // flight time (s) = (tofBase + tofPerInch * distance) * tofScale. measured ~0.7 s, one number for all
    // distances for now. to make it depend on distance, time a close and a far shot: tofPerInch = (t2 - t1) / (d2 - d1),
    // tofBase = t1 - tofPerInch * d1
    public static double tofBase = 0.7;
    public static double tofPerInch = 0;
    public static double tofScale = 1.0;

    public static double releaseLatency = 0.05; // s, from this loop to the ball leaving (feed time). turret lag is handled by Turret.kV
    public static double velocitySmoothing = 0.4; // 0..1, low pass on the robot velocity (1 = raw, lower = smoother)
    public static boolean velocityRobotFrame = false; // true if follower.velocity() comes back robot centric
    public static int iterations = 3;
    public static double maxShootSpeed = 0; // in/s, block feeding above this. 0 = no limit

    private JoinedTelemetry joinedTelemetry;
    private Robot robot;

    private double vx = 0, vy = 0; // in/s, field frame, smoothed
    private double flightTime = 0, aimOffset = 0, distanceOffset = 0;
    private Pose virtualGoal = null;
    private boolean lastRightTrigger = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap, red ? Alliance.RED : Alliance.BLUE);
        robot.setPose(robot.getEnd());
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {
        if (gamepad1.backWasPressed())
            robot.setPose(new Pose(70.5, 70.5, 0));

        joinedTelemetry.addData("Alliance", red ? "RED" : "BLUE");
        joinedTelemetry.addData("SOTM", sotmEnabled);
        joinedTelemetry.addData("Follower Pose", robot.follower.pose().toString());
        joinedTelemetry.addLine("Gamepad 1 back: reset pose to (70.5, 70.5, 0)");
        joinedTelemetry.update();
        robot.turret.setAimSource(Turret.AimSource.FUSED);
    }

    @Override
    public void start() {
        robot.turret.startTracking();
        robot.periodic();
    }

    @Override
    public void loop() {
        Scheduler.execute();

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, robot.follower.pose().heading()
        );
        robot.follower.manual(powers);

        if (gamepad1.startWasPressed()) robot.resetHeading();
        if (gamepad1.dpadLeftWasPressed()) sotmEnabled = !sotmEnabled;

        // offsets have to be set before robot.periodic(), which runs aim() and the shooter lookup
        updateCompensation();

        boolean speedOk = maxShootSpeed <= 0 || Math.hypot(vx, vy) <= maxShootSpeed;

        if (gamepad1.right_trigger_pressed) robot.intake();
        else if (gamepad1.left_trigger_pressed) robot.intake.intakeReverse();
        else robot.intake.intakeOff();

        if (gamepad1.right_bumper && speedOk) {
            robot.latch.open();
            robot.transfer.transferOn();
        } else if (gamepad1.rightBumperWasReleased() || (gamepad1.right_bumper && !speedOk)) {
            robot.latch.close();
            robot.transfer.transferOff();
            robot.intake.intakeOff();
        }

        boolean rightTrigger = gamepad2.right_trigger_pressed;
        if (rightTrigger && !lastRightTrigger) {
            if (robot.shooter.isTracking()) robot.shooter.stop();
            else robot.shooter.startTracking();
        }
        lastRightTrigger = rightTrigger;

        if (gamepad2.bWasPressed()) robot.shooter.setTargetVelocity(0);
        if (gamepad2.backWasPressed()) robot.toggleTurretKill();
        if (gamepad2.xWasPressed()) robot.turret.startTracking();

        robot.periodic();

        updateTelemetry(speedOk);
    }

    @Override
    public void stop() {
        robot.turret.setAimOffset(0);
        robot.shooter.setDistanceOffset(0);
        robot.setEnd();
        Scheduler.reset();
    }

    private void updateCompensation() {
        Pose pose = robot.follower.pose();
        Velocity v = robot.follower.velocity();

        double rawVx = v.vx, rawVy = v.vy;
        if (velocityRobotFrame) { // rotate robot frame -> field frame
            double c = Math.cos(pose.heading()), s = Math.sin(pose.heading());
            rawVx = v.vx * c - v.vy * s;
            rawVy = v.vx * s + v.vy * c;
        }
        vx += velocitySmoothing * (rawVx - vx);
        vy += velocitySmoothing * (rawVy - vy);

        Pose goal = robot.getGoal(); // last loop's pick, periodic() re-picks it after this

        if (!sotmEnabled) {
            flightTime = 0;
            aimOffset = 0;
            distanceOffset = 0;
            virtualGoal = goal;
            robot.turret.setAimOffset(0);
            robot.shooter.setDistanceOffset(0);
            return;
        }

        // where the robot will be when the ball leaves. heading kept as-is: turret kV feedforward handles turning
        Pose release = new Pose(pose.x() + vx * releaseLatency, pose.y() + vy * releaseLatency, pose.heading());

        Pose vg = goal;
        double t = 0;
        for (int i = 0; i < Math.max(1, iterations); i++) {
            t = flightTime(release.distance(vg));
            vg = new Pose(goal.x() - vx * t, goal.y() - vy * t);
        }

        flightTime = t;
        virtualGoal = vg;
        aimOffset = GoalAngleFilter.wrap(Turret.angleTo(release, vg) - Turret.angleTo(pose, goal));
        distanceOffset = release.distance(vg) - pose.distance(goal);

        robot.turret.setAimOffset(aimOffset);
        robot.shooter.setDistanceOffset(distanceOffset);
    }

    private static double flightTime(double distance) {
        return Math.max(0, (tofBase + tofPerInch * distance) * tofScale);
    }

    private void updateTelemetry(boolean speedOk) {
        joinedTelemetry.addData("SOTM (gp1 dpad left)", sotmEnabled);
        joinedTelemetry.addData("LoopTime Hz", robot.getLoopTimeHz());
        joinedTelemetry.addData("Follower Pose", robot.follower.pose().toString());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("v field (in/s)", "%.1f, %.1f", vx, vy);
        joinedTelemetry.addData("Speed (in/s)", Math.hypot(vx, vy));
        joinedTelemetry.addData("Speed OK to shoot", speedOk);
        joinedTelemetry.addData("Flight time (s)", flightTime);
        joinedTelemetry.addData("Aim offset (deg)", aimOffset);
        joinedTelemetry.addData("Distance offset (in)", distanceOffset);
        if (virtualGoal != null)
            joinedTelemetry.addData("Virtual goal", "%.1f, %.1f", virtualGoal.x(), virtualGoal.y());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Turret Target (deg)", robot.turret.getTargetDegrees());
        joinedTelemetry.addData("Turret Angle (deg)", robot.turret.getAngle());
        joinedTelemetry.addData("Turret Position (ticks)", robot.turret.getPosition());
        joinedTelemetry.addData("Turret Wraps", robot.turret.getWraps());
        joinedTelemetry.addData("Turret On Goal", robot.turret.atTarget());
        joinedTelemetry.addData("Turret Clamped", robot.turret.isClamped());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Shooter Tracking", robot.shooter.isTracking());
        joinedTelemetry.addData("Goal Distance (filtered, in)", robot.shooter.getGoalDistance());
        joinedTelemetry.addData("Shooter Target (ticks/s)", robot.shooter.getTargetVelocity());
        joinedTelemetry.addData("Shooter Velocity (ticks/s)", robot.shooter.getVelocity());
        joinedTelemetry.addData("Shooter At Target", robot.shooter.atTarget());
        joinedTelemetry.update();
    }
}
