package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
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

    private boolean lastRightTrigger = false; // gamepad2 right trigger last loop, for the tracking toggle

    // shoot sequence: transfer reverses (latch closed), then the latch opens, then intake + transfer feed
    public static double shootReverseSeconds = 0.3;   // transfer reverse time before the latch opens
    public static double shootLatchDelaySeconds = 0.3; // wait after the latch opens before feeding
    private boolean shooting = false;
    private final ElapsedTime shootTimer = new ElapsedTime();
    private boolean lastShootTrigger = false;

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



        boolean rightTrigger = gamepad2.right_trigger_pressed;
        if (rightTrigger && !lastRightTrigger) {
            if (robot.shooter.isTracking()) robot.shooter.stop();
            else robot.shooter.startTracking();
        }
        lastRightTrigger = rightTrigger;

        if (gamepad2.left_trigger_pressed) {
            robot.shooter.setTargetVelocity(shooterVelocity);
        }

        if (gamepad2.bWasPressed()) {
            robot.shooter.setTargetVelocity(0);
        }

        if (gamepad2.yWasPressed()) {
            //robot.flowerMech.toggle();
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



    // gamepad1 right trigger (hold): intake, latch closed. left trigger (press): toggle shooting, which runs
    // transfer reverse (shootReverseSeconds) -> latch opens -> wait (shootLatchDelaySeconds) -> intake + transfer
    // feed. holding the intake trigger cancels shooting. left bumper (hold): reverse intake + transfer
    private void intakeAndShootControls() {
        boolean intakeHeld = gamepad1.right_trigger_pressed;

        boolean shootTrigger = gamepad1.left_trigger_pressed;
        if (shootTrigger && !lastShootTrigger && !intakeHeld) {
            shooting = !shooting;
            if (shooting) shootTimer.reset();
        }
        lastShootTrigger = shootTrigger;

        if (intakeHeld) shooting = false;

        double shootTime = shootTimer.seconds();
        boolean shootReversing = shooting && shootTime < shootReverseSeconds;
        boolean shootFeeding = shooting && shootTime >= shootReverseSeconds + shootLatchDelaySeconds;

        // set every loop from the state, so the latch can never get stuck open (or start uncommanded)
        if (shooting && !shootReversing) robot.latch.open();
        else robot.latch.close();

        if (gamepad1.left_bumper) {
            robot.reverseIntake();
        } else if (intakeHeld || shootFeeding) {
            robot.feed();
        } else if (shootReversing) {
            robot.intake.intakeOff();
            robot.transfer.transferReverse();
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
