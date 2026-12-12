package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.Robot;

@Config
@Configurable

public class Teleop extends OpMode {

    JoinedTelemetry joinedTelemetry;

    Robot robot;
    final Alliance alliance;

    public static double shooterVelocity = 1475; // ticks/s while right bumper is held, change it live in panels

    // gamepad2 dpad up/down manual turret: one step on press, then another every turretRepeatSeconds while held
    public static double turretStepDegrees = 5;
    public static double turretRepeatSeconds = 0.15;
    private final ElapsedTime turretStepTimer = new ElapsedTime();

    // gamepad2 dpad left/right: trim where tracking aims, for drift. each press shifts the aim turretTrimStep deg
    // (left = ccw, right = cw). added after the goal filter, so limelight corrections keep working underneath it
    public static double turretTrimStep = 1;
    private double turretTrim = 0;

    // shoot (gamepad1 left trigger, hold): latch opens, wait shootLatchDelaySeconds, then intake + transfer feed.
    // releasing the trigger ends the command: intake + transfer off, latch closed
    public static double shootLatchDelaySeconds = 0.2;
    private Command shootCommand = null;

    public boolean hold = false;
    public double speed = 1;



    public Teleop(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance);
        robot.setPose(robot.getEnd()); //also resets the shooter's distance filter

        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {

        if (gamepad1.backWasPressed()) //skip the saved auto pose and start from the field center
            robot.setPose(new Pose(70.5, 70.5, 0));

        joinedTelemetry.addData("Robot Saved Pose", robot.getEnd()); //way to check saved pose after auto
        joinedTelemetry.addData("Follower Pose", robot.follower.pose().toString());
        joinedTelemetry.addLine("Gamepad 1 back: reset pose to (70.5, 70.5, 0)");
        joinedTelemetry.update();
        robot.turret.setAimSource(Turret.AimSource.FUSED); // pedro + limelight through GoalAngleFilter
    }

    @Override
    public void start() {
        robot.turret.startTracking(); //turret faces the closest goal for the whole match

        robot.periodic();
    }

    @Override
    public void loop() {

        Scheduler.execute();

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, robot.follower.pose().heading()
        );
        robot.follower.manual(powers);


        if (gamepad1.startWasPressed())
            robot.resetHeading();

        intakeAndShootControls();

        if (gamepad1.yWasPressed()) {
            Scheduler.schedule(robot.flowerMech.up());
        }

        if (gamepad1.aWasPressed()) {
            Scheduler.schedule(robot.flowerMech.down());
        }



        // gamepad2 a: toggle shooter tracking
        if (gamepad2.aWasPressed()) {
            if (robot.shooter.isTracking()) robot.shooter.stop();
            else robot.shooter.startTracking();
        }

        if (gamepad2.left_trigger_pressed) {
            robot.shooter.setTargetVelocity(shooterVelocity);
        }

        if (gamepad2.bWasPressed()) {
            robot.shooter.setTargetVelocity(0);
        }

        if (gamepad2.yWasPressed()) {
            turretTrim = 0; // reset the dpad left/right aim trim
        }

        if (gamepad2.startWasPressed()) {
            robot.relocalizeCorner();
        }

        if (gamepad2.backWasPressed()) {
            robot.toggleTurretKill();
        }

        manualTurret();

        robot.periodic();

        updateTelemetry();

    }

    @Override
    public void stop() { //what happens when stop button is clicked
        robot.setEnd();
        Scheduler.reset();
    }



    // runs once per left trigger press: latch opens -> wait shootLatchDelaySeconds -> intake + transfer on,
    // until the trigger is released. ending (released, or cancelled by Scheduler.reset) stops the feed and
    // closes the latch, so the latch can't get stuck open
    private Command buildShootCommand() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    robot.intakeOff();
                    robot.latch.open();
                    timer.reset();
                })
                .setExecute(() -> {
                    if (timer.seconds() >= shootLatchDelaySeconds) robot.feed();
                })
                .setDone(() -> !gamepad1.left_trigger_pressed)
                .setEnd(end -> robot.stopFeed());
    }

    private boolean isShooting() {
        return shootCommand != null && Scheduler.isScheduled(shootCommand);
    }

    // gamepad1 left trigger (hold): shoot command above. while it runs it owns the latch, intake and transfer.
    // otherwise right trigger (hold): intake, latch closed. left bumper (hold): reverse intake + transfer
    private void intakeAndShootControls() {
        if (gamepad1.leftTriggerWasPressed() && !isShooting()) {
            shootCommand = buildShootCommand();
            Scheduler.schedule(shootCommand);
        }

        if (isShooting()) return;

        robot.latch.close();
        if (gamepad1.left_bumper) {
            robot.reverseIntake();
        } else if (gamepad1.right_trigger_pressed) {
            robot.feed();
        } else {
            robot.intakeOff();
        }
    }

    // dpad up = +5 deg (left / ccw), dpad down = -5 deg (right / cw). steps from the current target so held
    // steps add up, and setTarget clips to the turret limits. stepping stops goal tracking, x goes back to it
    private void manualTurret() {
        double direction = 0;
        if (gamepad2.dpad_up) direction += 3;
        if (gamepad2.dpad_down) direction -= 3;

        // read both every loop (no ||) so neither press flag is left latched for a later loop
        boolean upPressed = gamepad2.dpadUpWasPressed();
        boolean downPressed = gamepad2.dpadDownWasPressed();
        boolean pressed = upPressed || downPressed;
        if (direction != 0 && (pressed || turretStepTimer.seconds() >= turretRepeatSeconds)) {
            robot.turret.setTargetDegrees(robot.turret.getTargetDegrees() + direction * turretStepDegrees);
            turretStepTimer.reset();
        }

        if (gamepad2.xWasPressed()) {
            robot.setTurretKilled(false); // starts tracking and keeps the kill switch flag in sync
        }

        // trim: read both every loop so neither press flag stays latched
        boolean trimLeft = gamepad2.dpadLeftWasPressed();
        boolean trimRight = gamepad2.dpadRightWasPressed();
        if (trimLeft) turretTrim += turretTrimStep;
        if (trimRight) turretTrim -= turretTrimStep;
        robot.turret.setAimOffset(turretTrim);
    }

    public void updateTelemetry() {
        joinedTelemetry.addData("LoopTime Hz", robot.getLoopTimeHz());
        joinedTelemetry.addLine();
        joinedTelemetry.addData("Follower Pose", robot.follower.pose().toString());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Intake full", robot.transfer.isFull());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Turret Angle (deg)", robot.turret.getAngle());
        joinedTelemetry.addData("Turret Target (deg)", robot.turret.getTargetDegrees());
        joinedTelemetry.addData("Turret Position (ticks)", robot.turret.getPosition());
        joinedTelemetry.addData("Turret Trim (deg)", turretTrim);
        joinedTelemetry.addData("Turret Wraps", robot.turret.getWraps());
        joinedTelemetry.addData("Turret On Goal", robot.turret.atTarget());
        joinedTelemetry.addData("Turret Kill Switch", robot.isTurretKilled());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Shooter Tracking", robot.shooter.isTracking());
        joinedTelemetry.addData("Goal Distance (filtered, in)", robot.shooter.getGoalDistance());
        joinedTelemetry.addData("Shooter Target (ticks/s)", robot.shooter.getTargetVelocity());
        joinedTelemetry.addData("Shooter Velocity (ticks/s)", robot.shooter.getVelocity());
        joinedTelemetry.addData("Shooter At Target", robot.shooter.atTarget());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Latch Open", robot.latch.isOpen());
        joinedTelemetry.addData("Hold Position", hold);
        joinedTelemetry.update();
    }
}
