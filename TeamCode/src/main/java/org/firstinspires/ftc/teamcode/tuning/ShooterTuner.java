package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

// builds Shooter's tables: distance -> target velocity and distance -> hood (DISTANCES / VELOCITIES / HOODS)
//
// init: dpad left = blue, dpad right = red (sets the limelight tag pipeline), right bumper = distance source
// the robot has to start on the start pose below (field center by default) or the pinpoint distance is off
//
// driving: left stick translate, right stick turn (field centric)
// dpad up/down = velocity +/- step, a = spin up to that velocity, b = spin down
// dpad right/left = hood +/- hoodStep (hoodPos is also editable in panels)
// right bumper = cycle distance source: PINPOINT (odometry), LIMELIGHT (tags only), FUSED (Shooter's filter)
// x = record (distance, velocity, hood), back = clear recorded points, left bumper = put the follower back on the start pose
// y = toggle table mode: velocity AND hood follow the chosen distance through Shooter's tables, to check them
// right trigger = intake
//
// how to use: drive to a distance, adjust velocity and hood until shots go in, press x, repeat at a few
// distances, then copy the DISTANCES / VELOCITIES / HOODS lines from telemetry into Shooter
@Configurable
@Config
@TeleOp
public class ShooterTuner extends OpMode {
    public enum DistanceSource { PINPOINT, LIMELIGHT, FUSED }

    public static DistanceSource distanceSource = DistanceSource.FUSED;
    public static double step = 25;          // ticks/s per dpad press
    public static double startVelocity = 1300;
    public static double hoodPos = Shooter.closePos; // servo position 0-1, manual mode
    public static double hoodStep = 0.01;            // per dpad press
    public static double ticksPerRev = 28;   // flywheel motor encoder, for the rpm readout
    public static double startX = 70.5, startY = 70.5, startHeadingDeg = 0; // field center

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Limelight limelight;
    private Alliance alliance = Alliance.RED;

    private Pose goal = null; // current goal, kept so it doesn't flicker between the two cells
    private double manualVelocity = startVelocity;
    private boolean tableMode = false;
    private String status = "";

    private final List<double[]> points = new ArrayList<>(); // {distance, velocity, hood}, sorted by distance

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        manualVelocity = startVelocity;
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed()) alliance = Alliance.BLUE;
        if (gamepad1.dpadRightWasPressed()) alliance = Alliance.RED;
        if (gamepad1.rightBumperWasPressed()) cycleDistanceSource();

        telemetry.addData("Alliance", alliance + " (dpad left/right to change)");
        telemetry.addData("Distance source", distanceSource + " (right bumper to change)");
        telemetry.addData("Start pose", "(%.1f, %.1f) %.0f deg", startX, startY, startHeadingDeg);
        telemetry.addLine("put the robot on the start pose, the pinpoint distance comes from odometry");
        telemetry.update();
    }

    @Override
    public void start() {
        // made here instead of init() so the alliance picked during init sets the tag pipeline
        follower = Constants.create(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        limelight = new Limelight(hardwareMap, alliance);
        limelight.switchToShootPipeline();
        resetPose();
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, pose.heading()
        );
        follower.manual(powers);

        // one read of the limelight per loop, everything below uses what it cached
        limelight.periodic();

        goal = pickGoal(pose);
        int[] goalTags = Robot.cellTags(goal, alliance);

        double pinpointDistance = pose.distance(goal);
        double limelightDistance = limelight.distanceToGoal(goalTags); // held between frames, NaN with no tag
        // the filter runs every loop whatever the source, so FUSED is already settled when you switch to it
        double fusedDistance = shooter.updateDistance(pose, goal, limelight.freshDistanceToGoal(goalTags));
        double distance = chosenDistance(pinpointDistance, limelightDistance, fusedDistance);

        if (gamepad1.dpadUpWasPressed()) setManualVelocity(manualVelocity + step);
        if (gamepad1.dpadDownWasPressed()) setManualVelocity(manualVelocity - step);
        if (gamepad1.dpadRightWasPressed()) hoodPos += hoodStep;
        if (gamepad1.dpadLeftWasPressed()) hoodPos -= hoodStep;
        hoodPos = Math.max(0, Math.min(1, hoodPos));

        if (gamepad1.aWasPressed()) setManualVelocity(manualVelocity);
        if (gamepad1.bWasPressed()) {
            tableMode = false;
            shooter.stop();
        }
        if (gamepad1.yWasPressed()) {
            tableMode = !tableMode;
            if (tableMode) shooter.startTracking();
            else setManualVelocity(manualVelocity);
        }
        if (gamepad1.rightBumperWasPressed()) cycleDistanceSource();
        if (gamepad1.xWasPressed()) record(distance);
        if (gamepad1.backWasPressed()) {
            points.clear();
            status = "cleared";
        }
        if (gamepad1.leftBumperWasPressed()) resetPose();

        if (gamepad1.rightTriggerWasPressed()) intake.intakeOn();
        if (gamepad1.rightTriggerWasReleased()) intake.intakeOff();

        if (tableMode) {
            // no distance (limelight with no tag in view): keep the last target instead of jumping
            if (!Double.isNaN(distance)) shooter.applyTable(distance);
        } else {
            // set every loop so changing hoodPos in panels takes effect live
            shooter.setHoodPos(hoodPos);
        }

        shooter.periodic();

        telemetry.addData("Mode", tableMode ? "TABLE (y to go back to manual)" : "MANUAL (y for table mode)");
        telemetry.addData("Distance source", distanceSource + " (right bumper to change)");
        if (!status.isEmpty()) telemetry.addData("Last action", status);
        telemetry.addLine();

        // distance telemetry, all three every loop so you can compare them
        telemetry.addData("Pose", "(%.1f, %.1f) %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Goal", "(%.0f, %.0f) %s", goal.x(), goal.y(),
                limelight.visibleTagIds().isEmpty() ? "from pinpoint" : "tags " + limelight.visibleTagIds());
        // if tags are in view and the limelight distance matches the OTHER goal's pinpoint number, the tag ids are
        // mapped to the wrong cell: flip Shooter.swapRedCellTags / swapBlueCellTags. if it matches the tag-picked goal, the camera is
        // really looking at that cell (point the robot at the cell you're tuning)
        Pose audienceGoal = new Pose(Shooter.goalX, Shooter.audienceGoalY);
        Pose farGoal = new Pose(Shooter.goalX, Shooter.farGoalY);
        telemetry.addData("Pinpoint to audience / far", "%.1f / %.1f in (closest: %s)",
                pose.distance(audienceGoal), pose.distance(farGoal),
                Shooter.closestGoal(pose).y() == Shooter.audienceGoalY ? "audience" : "far");
        telemetry.addData("Goal picked", "%s%s", goal.y() == Shooter.audienceGoalY ? "audience" : "far",
                (alliance == Alliance.RED ? Shooter.swapRedCellTags : Shooter.swapBlueCellTags) ? " (tags swapped)" : "");
        telemetry.addData("Pinpoint distance", "%.1f in", pinpointDistance);
        telemetry.addData("Limelight distance", Double.isNaN(limelightDistance) ? "no tag" : String.format(Locale.US, "%.1f in", limelightDistance));
        telemetry.addData("Fused distance", "%.1f in", fusedDistance);
        telemetry.addData("Using", Double.isNaN(distance) ? "NO DISTANCE" : String.format(Locale.US, "%.1f in", distance));
        telemetry.addLine();

        // shooter telemetry
        telemetry.addData("Manual velocity", "%.0f ticks/s (%.0f rpm)", manualVelocity, toRpm(manualVelocity));
        telemetry.addData("Target velocity", "%.0f ticks/s (%.0f rpm)", shooter.getTargetVelocity(), toRpm(shooter.getTargetVelocity()));
        telemetry.addData("Actual velocity", "%.0f ticks/s (%.0f rpm)", shooter.getVelocity(), toRpm(shooter.getVelocity()));
        telemetry.addData("At target", shooter.atTarget());
        telemetry.addData("Manual hood", "%.3f", hoodPos);
        telemetry.addData("Hood", "%.3f", shooter.getHoodPos());
        if (!Double.isNaN(distance)) {
            telemetry.addData("Current table says", "%.0f ticks/s, hood %.3f",
                    Shooter.velocityFor(distance), Shooter.hoodFor(distance));
        }
        telemetry.addLine();

        addRecordedTelemetry();
        telemetry.update();
    }

    // the cell the limelight sees if there is one (it can't see both), otherwise the closest by pinpoint
    // same as Robot, so the pinpoint and fused distances are to the goal the limelight is measuring
    private Pose pickGoal(Pose pose) {
        Pose audience = new Pose(Shooter.goalX, Shooter.audienceGoalY);
        if (anyVisible(Robot.cellTags(audience, alliance))) return audience;
        Pose far = new Pose(Shooter.goalX, Shooter.farGoalY);
        if (anyVisible(Robot.cellTags(far, alliance))) return far;
        return Shooter.closestGoal(pose, goal);
    }

    private boolean anyVisible(int[] cell) {
        List<Integer> visible = limelight.visibleTagIds();
        for (int id : cell) {
            if (visible.contains(id)) return true;
        }
        return false;
    }

    private double chosenDistance(double pinpoint, double limelight, double fused) {
        switch (distanceSource) {
            case PINPOINT: return pinpoint;
            case LIMELIGHT: return limelight;
            default: return fused;
        }
    }

    private void cycleDistanceSource() {
        DistanceSource[] sources = DistanceSource.values();
        distanceSource = sources[(distanceSource.ordinal() + 1) % sources.length];
    }

    private void resetPose() {
        follower.setPose(new Pose(startX, startY, Math.toRadians(startHeadingDeg)));
        goal = null;
        shooter.resetFilter(); // the pose jump would read as motion otherwise
    }

    private void setManualVelocity(double velocity) {
        manualVelocity = Math.max(0, velocity);
        tableMode = false;
        shooter.setTargetVelocity(manualVelocity);
    }

    private void record(double distance) {
        if (Double.isNaN(distance)) {
            status = "not recorded: no " + distanceSource + " distance (no tag in view?)";
            return;
        }
        if (shooter.getTargetVelocity() <= 0 || Double.isNaN(shooter.getHoodPos())) {
            status = "not recorded: spin up first";
            return;
        }
        points.add(new double[] {distance, shooter.getTargetVelocity(), shooter.getHoodPos()});
        points.sort(Comparator.comparingDouble(p -> p[0])); // the tables need increasing distances
        status = String.format(Locale.US, "recorded %.1f in, %.0f ticks/s, hood %.3f",
                distance, shooter.getTargetVelocity(), shooter.getHoodPos());
    }

    // printed in the same format as Shooter's tables so they can be copied straight in
    private void addRecordedTelemetry() {
        telemetry.addLine("--- Recorded (x = add, back = clear) ---");
        if (points.isEmpty()) {
            telemetry.addLine("none yet");
            return;
        }

        StringBuilder distances = new StringBuilder();
        StringBuilder velocities = new StringBuilder();
        StringBuilder hoods = new StringBuilder();
        for (int i = 0; i < points.size(); i++) {
            String sep = i == 0 ? "" : ", ";
            distances.append(sep).append(String.format(Locale.US, "%.1f", points.get(i)[0]));
            velocities.append(sep).append(String.format(Locale.US, "%.0f", points.get(i)[1]));
            hoods.append(sep).append(String.format(Locale.US, "%.3f", points.get(i)[2]));
        }
        telemetry.addLine("DISTANCES = {" + distances + "};");
        telemetry.addLine("VELOCITIES = {" + velocities + "};");
        telemetry.addLine("HOODS = {" + hoods + "};");
        if (points.size() < 2)
            telemetry.addLine("need at least 2 points for the tables");
    }

    private static double toRpm(double ticksPerSecond) {
        return ticksPerSecond / ticksPerRev * 60;
    }

    @Override
    public void stop() {
        // null if stopped during init
        if (shooter != null) shooter.stop();
    }
}
