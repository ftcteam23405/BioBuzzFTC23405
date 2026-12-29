package org.firstinspires.ftc.teamcode.opmodes.autonomous.programs;

import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.ComplementaryShootPreloadParkPath;


@Configurable
public class ComplementaryShootPreloadPark extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final ComplementaryShootPreloadParkPath paths = new ComplementaryShootPreloadParkPath();

    public static boolean trackTurret = false;
    public static double launchDeg = 30;

    public static double latchDelayMs = 500; // latch opens, then the intake + transfer start after this (same as teleop)
    public static double launchMs = 4000;
    public static double aimTimeoutMs = 1500;

    public ComplementaryShootPreloadPark(Alliance alliance) {
        this.alliance = alliance;
    }

    private Command launch() {
        return sequential(
                race(
                        Commands.waitUntil(() -> robot.shooter.atTarget() && robot.turret.atTarget()),
                        Commands.waitMs(aimTimeoutMs)
                ),
                Commands.instant(robot.latch::open),
                Commands.waitMs(latchDelayMs),
                Commands.instant(robot::feed),
                Commands.waitMs(launchMs),
                Commands.instant(robot::stopFeed) // intake + transfer off, latch closed
        );
    }

    public Command autoRoutine() {
        return sequential(
                launch(),

                robot.turret.toTargetDegrees(0),
                Commands.instant(robot.shooter::stop),
                follow(robot.follower, paths.park())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, alliance);
        robot.setPose(paths.startPose);
        robot.latch.close();
    }

    @Override
    public void init_loop() {
        robot.checkTurret(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        robot.flowerMech.toUp();
        robot.shooter.startTracking();
        if (trackTurret) robot.turret.startTracking();
        else robot.turret.setTargetDegrees(launchDeg);
        Scheduler.schedule(autoRoutine());
    }

    @Override
    public void loop() {
        Scheduler.execute();
        robot.periodic();
        robot.showTurretWarning(telemetry);
        telemetry.addData("X", robot.follower.pose().x());
        telemetry.addData("Y", robot.follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Follower Mode", robot.follower.mode());
        telemetry.addData("Path completion", robot.follower.completion());
        telemetry.addData("Goal Distance (in)", robot.shooter.getGoalDistance());
        telemetry.addData("Shooter Target (ticks/s)", robot.shooter.getTargetVelocity());
        telemetry.addData("Shooter Velocity (ticks/s)", robot.shooter.getVelocity());
        telemetry.addData("Turret Target (deg)", robot.turret.getTargetDegrees());
        telemetry.addData("Turret Angle (deg)", robot.turret.getAngle());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.setEnd();
        Scheduler.reset();
    }
}
