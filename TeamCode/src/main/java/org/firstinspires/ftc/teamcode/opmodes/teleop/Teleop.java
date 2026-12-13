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
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commandbase.Robot;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.Date;
import java.util.Locale;

@Config
@Configurable

public class Teleop extends OpMode {

    JoinedTelemetry joinedTelemetry;

    Robot robot;
    final Alliance alliance;

    public static double shooterVelocity = 1430;
    // gamepad2 right/left bumper: +/- this many ticks/s on shooterVelocity per press
    public static double shooterVelocityStep = 10;

    // gamepad2 dpad up/down manual turret: one step on press, then another every turretRepeatSeconds while held
    public static double turretStepDegrees = 5;
    public static double turretRepeatSeconds = 0.15;
    private final ElapsedTime turretStepTimer = new ElapsedTime();

    // gamepad2 dpad left/right: trim where tracking aims, for drift. each press shifts the aim turretTrimStep deg
    // (left = ccw, right = cw). added after the goal filter, so limelight corrections keep working underneath it
    public static double turretTrimStep = 5;
    private double turretTrim = 0;

    // shoot (gamepad1 left trigger, hold): intake + transfer reverse for shootOuttakeSeconds, latch opens,
    // wait shootLatchDelaySeconds, then intake + transfer feed.
    // releasing the trigger ends the command: intake + transfer off, latch closed
    public static double shootOuttakeSeconds = 0.05;
    public static double shootLatchDelaySeconds = 0.15;
    private Command shootCommand = null;

    public boolean hold = false;
    public double speed = 1;

    // telemetry is only built and sent this often. sending it (driver station + panels) every loop costs loop time
    public static double telemetryPeriodMs = 100;
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private long loopStartNanos = 0;
    private double opmodeMs = 0; // ms the last loop() spent outside robot.periodic() and telemetry

    // shooter history: one comma separated row per loop while the shooter is spinning, the last shooterLogRows
    // rows are shown at the bottom of telemetry. stop the shooter (gamepad2 b) and the history stops changing,
    // so it can be copied out of panels and pasted into a spreadsheet. reading the current costs ~1-2 ms a
    // loop, so turn logShooter off for matches
    public static boolean logShooter = true;
    public static int shooterLogRows = 50;
    private static final String SHOOTER_LOG_HEADER =
            "time_s,loop_ms,target,velocity,error,power,current_a,battery_v,shooting,latch_open,transfer_full";
    private final ArrayDeque<String> shooterLog = new ArrayDeque<>();
    private final ElapsedTime shooterLogTimer = new ElapsedTime();
    private long lastLogNanos = 0;

    // shooter csv: the same rows as the history above, every loop the shooter has a target, for the whole
    // teleop. a new file each time teleop starts, in the hub's internal storage:
    //   /sdcard/FIRST/shooter_logs/shooter_<date>_<time>.csv
    // pull it with: adb pull /sdcard/FIRST/shooter_logs   (telemetry shows the file name). checked at start,
    // turn off for matches
    public static boolean logShooterCsv = true;
    private static final File CSV_FOLDER = new File(AppUtil.ROOT_FOLDER, "shooter_logs");
    private static final double CSV_FLUSH_SECONDS = 2; // a dead battery or crash loses at most this much
    private BufferedWriter csv;
    private String csvStatus = "off";
    private final ElapsedTime csvFlushTimer = new ElapsedTime();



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

        shooterLog.clear();
        shooterLogTimer.reset();
        lastLogNanos = System.nanoTime();
        if (logShooterCsv) openCsv();

        robot.periodic();
    }

    @Override
    public void loop() {
        loopStartNanos = System.nanoTime();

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

        // gamepad2 right/left bumper: bump the manual shooter velocity up/down. read both every loop so
        // neither press flag stays latched
        boolean velocityUp = gamepad2.rightBumperWasPressed();
        boolean velocityDown = gamepad2.leftBumperWasPressed();
        if (velocityUp) shooterVelocity += shooterVelocityStep;
        if (velocityDown) shooterVelocity = Math.max(0, shooterVelocity - shooterVelocityStep);
        // already spinning at a fixed velocity (not tracking): apply the new value right away
        if ((velocityUp || velocityDown) && !robot.shooter.isTracking() && robot.shooter.getTargetVelocity() > 0) {
            robot.shooter.setTargetVelocity(shooterVelocity);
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
        opmodeMs = (System.nanoTime() - loopStartNanos) / 1e6 - robot.getPeriodicMs();

        logShooterSample();

        if (telemetryTimer.milliseconds() >= telemetryPeriodMs) {
            telemetryTimer.reset();
            updateTelemetry();
        }

    }

    @Override
    public void stop() { //what happens when stop button is clicked
        robot.setEnd();
        Scheduler.reset();
        closeCsv();
    }

    // one row per loop while the shooter has a target, oldest dropped past shooterLogRows. values are what
    // periodic() just used and sent
    private void logShooterSample() {
        long now = System.nanoTime();
        double loopMs = (now - lastLogNanos) / 1e6;
        lastLogNanos = now;

        boolean toFile = csv != null && logShooterCsv;
        if (!logShooter && !toFile) return;
        double target = robot.shooter.getTargetVelocity();
        if (target <= 0) return;

        double velocity = robot.shooter.getVelocity();
        String row = String.format(Locale.US, "%.3f,%.1f,%.0f,%.0f,%.0f,%.4f,%.2f,%.2f,%d,%d,%d",
                shooterLogTimer.seconds(), loopMs, target, velocity, target - velocity,
                robot.shooter.getPower(), robot.shooter.getCurrent(), robot.shooter.getBatteryVoltage(),
                isShooting() ? 1 : 0, robot.latch.isOpen() ? 1 : 0, robot.transfer.isFull() ? 1 : 0);

        if (logShooter) {
            shooterLog.addLast(row);
            while (shooterLog.size() > Math.max(0, shooterLogRows)) shooterLog.removeFirst();
        }
        if (toFile) writeCsv(row);
    }

    private void openCsv() {
        closeCsv();
        String name = "shooter_" + new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date()) + ".csv";
        try {
            if (!CSV_FOLDER.isDirectory() && !CSV_FOLDER.mkdirs()) throw new IOException("can't make " + CSV_FOLDER);
            csv = new BufferedWriter(new FileWriter(new File(CSV_FOLDER, name)), 1 << 16);
            csv.write(SHOOTER_LOG_HEADER);
            csv.newLine();
            csvFlushTimer.reset();
            csvStatus = "writing " + name;
        } catch (IOException e) {
            csv = null;
            csvStatus = "FAILED: " + e.getMessage();
        }
    }

    // rows sit in memory and go to storage every CSV_FLUSH_SECONDS, so the loop isn't writing flash every time
    private void writeCsv(String row) {
        try {
            csv.write(row);
            csv.newLine();
            if (csvFlushTimer.seconds() >= CSV_FLUSH_SECONDS) {
                csvFlushTimer.reset();
                csv.flush();
            }
        } catch (IOException e) {
            closeCsv();
            csvStatus = "FAILED: " + e.getMessage();
        }
    }

    private void closeCsv() {
        if (csv == null) return;
        try {
            csv.close(); // flushes what's left
        } catch (IOException ignored) {
        }
        csv = null;
    }



    // runs once per left trigger press: intake + transfer reverse for shootOuttakeSeconds (pulls balls off the
    // latch) -> latch opens -> wait shootLatchDelaySeconds -> intake + transfer on, until the trigger is released.
    // ending (released, or cancelled by Scheduler.reset) stops the feed and closes the latch, so the latch can't
    // get stuck open
    private Command buildShootCommand() {
        ElapsedTime timer = new ElapsedTime();
        boolean[] latchOpened = {false};
        return Command.build()
                .setStart(() -> {
                    robot.reverseIntake();
                    latchOpened[0] = false;
                    timer.reset();
                })
                .setExecute(() -> {
                    double t = timer.seconds();
                    if (t < shootOuttakeSeconds) return;
                    if (!latchOpened[0]) {
                        robot.intakeOff();
                        robot.latch.open();
                        latchOpened[0] = true;
                    }
                    if (t >= shootOuttakeSeconds + shootLatchDelaySeconds) robot.feed();
                })
                .setDone(() -> !gamepad1.left_trigger_pressed)
                .setEnd(end -> robot.stopFeed());
    }

    private boolean isShooting() {
        return shootCommand != null && Scheduler.isScheduled(shootCommand);
    }

    // gamepad1 left trigger (hold): shoot command above. the left trigger has priority: while it's held (or the
    // shoot command is still running) the right trigger and right bumper are ignored, so holding both triggers
    // shoots and the intake controls can't fight the shoot command over the latch, intake and transfer.
    // otherwise right trigger (hold): intake only (transfer off), latch closed. right bumper (hold): reverse intake + transfer
    private void intakeAndShootControls() {
        if (gamepad1.left_trigger_pressed) {
            // level, not edge: if the trigger is held and no shoot command is running, start one
            if (!isShooting()) {
                shootCommand = buildShootCommand();
                Scheduler.schedule(shootCommand);
            }
            return;
        }

        if (isShooting()) return;

        robot.latch.close();
        if (gamepad1.right_bumper) {
            robot.reverseIntake();
        } else if (gamepad1.right_trigger_pressed) {
            // intake only: the transfer runs only while shooting (left trigger)
            robot.intake.intakeOn();
            robot.transfer.transferOff();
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
        joinedTelemetry.addData("Worst loop (ms)", robot.getWorstLoopMs());
        joinedTelemetry.addData("Robot periodic (ms)", robot.getLoopBreakdown());
        joinedTelemetry.addData("Opmode, not periodic (ms)", opmodeMs);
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
        joinedTelemetry.addData("Shooter Manual Velocity (ticks/s)", shooterVelocity);
        joinedTelemetry.addData("Shooter Target (ticks/s)", robot.shooter.getTargetVelocity());
        joinedTelemetry.addData("Shooter Velocity (ticks/s)", robot.shooter.getVelocity());
        joinedTelemetry.addData("Shooter Error (ticks/s)", robot.shooter.getTargetVelocity() - robot.shooter.getVelocity());
        joinedTelemetry.addData("Shooter Power", robot.shooter.getPower());
        joinedTelemetry.addData("Shooter Current (A)", robot.shooter.getCurrent());
        joinedTelemetry.addData("Battery (V)", robot.shooter.getBatteryVoltage());
        joinedTelemetry.addData("Shooter At Target", robot.shooter.atTarget());
        joinedTelemetry.addLine();

        joinedTelemetry.addData("Latch Open", robot.latch.isOpen());
        joinedTelemetry.addData("Hold Position", hold);
        joinedTelemetry.addData("Shooter CSV", csvStatus);

        if (logShooter) {
            joinedTelemetry.addLine();
            joinedTelemetry.addLine("Shooter history (oldest first):");
            joinedTelemetry.addLine(SHOOTER_LOG_HEADER);
            for (String row : shooterLog) joinedTelemetry.addLine(row);
        }
        joinedTelemetry.update();
    }
}
