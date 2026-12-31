package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.ShootOnTheMove;

import java.util.List;

// SHOOT ON THE MOVE test. same driving / intake / shooting as Teleop, plus ShootOnTheMove, which has the math and the
// numbers to tune. with it off this drives exactly like Teleop.
//
// gamepad1: drive, RT intake, LT reverse, RB feed (only shoots when "Waiting for" is empty), start reset heading,
//           back reset pose (init), dpad left = toggle shooting on the move (compare the same run with and without)
// gamepad2: RT toggle shooter tracking, B shooter off, back turret kill switch, X turret tracking
//
// tuning order, one thing at a time:
// 1. standing still: shots go in from every distance in the shooter table. fix the table first if they don't
// 2. push the robot by hand, check "v field" signs match the pedro axes (if they look rotated with heading, flip
//    velocityRobotFrame), and that the aim offset points BEHIND the direction of travel
// 3. drive straight at / away from the goal at a steady speed. too far in the direction of travel -> raise
//    flightTimeScale, not far enough -> lower it
// 4. strafe past the goal. same as 3, and if it only misses while strafing look at the turret error
// 5. drive and turn together
@Config
@Configurable
@TeleOp(name = "SOTMTest", group = "test")
public class SOTMTest extends OpMode {

    public static boolean red = true;           // alliance, change before init
    public static boolean sotmEnabled = true;   // also toggled with gamepad1 dpad left

    private JoinedTelemetry joinedTelemetry;
    private Robot robot;

    private final ShootOnTheMove moving = new ShootOnTheMove();
    private List<String> waitingFor; // from last loop, empty = shoot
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
        waitingFor = moving.waitingFor(robot.turret, robot.shooter);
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

        // has to run before robot.periodic(), which aims the turret and looks up the shooter velocity.
        // getGoal() is last loop's pick
        if (sotmEnabled) moving.update(robot.follower.pose(), robot.follower.velocity(), robot.getGoal(),
                robot.turret, robot.shooter, System.nanoTime());
        else moving.off(robot.turret, robot.shooter);

        boolean ready = !sotmEnabled || waitingFor.isEmpty();

        if (gamepad1.right_bumper && ready) {
            robot.transferLatch.open();
            robot.transfer.transferOn();
            if (gamepad1.right_trigger_pressed) robot.intake.intakeOn();
            else if (gamepad1.left_trigger_pressed) robot.intake.intakeReverse();
            else robot.intake.intakeOff();
        } else if (gamepad1.right_trigger_pressed) {
            robot.intake();
        } else if (gamepad1.left_trigger_pressed) {
            robot.transferLatch.close();
            robot.transfer.transferOff();
            robot.intake.intakeReverse();
        } else {
            robot.stopFeed();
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
        waitingFor = moving.waitingFor(robot.turret, robot.shooter);

        robot.log.bool("ShootOnTheMove/On", sotmEnabled);
        robot.log.poseIfAny("ShootOnTheMove/AimPoint", sotmEnabled ? moving.getAimPoint() : null);
        robot.log.number("ShootOnTheMove/FlightTime", moving.getFlightTime());
        robot.log.number("ShootOnTheMove/ShotDistance", moving.getShotDistance());
        robot.log.text("ShootOnTheMove/WaitingFor", String.join(", ", waitingFor));
        updateTelemetry();
    }

    @Override
    public void stop() {
        moving.off(robot.turret, robot.shooter);
        robot.setEnd();
        Scheduler.reset();
    }

    private void updateTelemetry() {
        joinedTelemetry.addData("SOTM (gp1 dpad left)", sotmEnabled);
        joinedTelemetry.addData("LoopTime Hz", robot.getLoopTimeHz());
        joinedTelemetry.addData("Follower Pose", robot.follower.pose().toString());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Waiting for", sotmEnabled ? String.join(", ", waitingFor) : "");
        joinedTelemetry.addData("v field (in/s)", "%.1f, %.1f", moving.getVx(), moving.getVy());
        joinedTelemetry.addData("Speed (in/s)", moving.getSpeed());
        joinedTelemetry.addData("Flight time (s)", moving.getFlightTime());
        joinedTelemetry.addData("Aim offset (deg)", moving.getAimOffset());
        joinedTelemetry.addData("Distance offset (in)", moving.getDistanceOffset());
        Pose aimPoint = moving.getAimPoint();
        if (aimPoint != null)
            joinedTelemetry.addData("Aim point", "%.1f, %.1f", aimPoint.x(), aimPoint.y());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Turret Target (deg)", robot.turret.getTargetDegrees());
        joinedTelemetry.addData("Turret Angle (deg)", robot.turret.getAngle());
        robot.showTurretWarning(joinedTelemetry);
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
