package org.firstinspires.ftc.teamcode.opmodes.autonomous.programs;

import static com.pedropathing.ivy.groups.Groups.parallel;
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
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.CloseStart1TipPath;

// close start, 1 tip: spin up and shoot the preloads from the start, then curve up the wall to park
// blue runs red's coordinates with the field turned 180, so both alliances use the same path
@Configurable
public class CloseStart1Tip extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final CloseStart1TipPath paths = new CloseStart1TipPath();

    public static double launch1Deg = 90; // robot starts at heading 0 now (was 180 at -90), so the goal is on the other side
    public static double shooterVelocity = 1400; // ticks/s, fixed for now instead of distance tracking

    public static double spinUpTime = 2000;
    public static double latchDelayMs = 500; // latch opens, then the intake + transfer start after this (same as teleop)
    public static double launchMs = 4000;
    public static double aimTimeoutMs = 1500;
    public static double flowerUpDelayMs = 300;

    public CloseStart1Tip(Alliance alliance) {
        this.alliance = alliance;
    }

    // wait for the shooter + turret (or time out), open the latch, give it time to clear, then feed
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
                // preloads
                Commands.waitMs(spinUpTime),
                launch(),

                // park: shooter off, then stow the turret + flower mech on the way
                Commands.instant(robot.shooter::stop),
                parallel(
                        follow(robot.follower, paths.park()),
                        robot.turret.toTargetDegrees(0),
                        sequential(Commands.waitMs(flowerUpDelayMs), robot.flowerMech.up())
                )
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
        // fixed shooter velocity for now instead of distance tracking
        robot.shooter.setTargetVelocity(shooterVelocity);
        robot.turret.setTargetDegrees(launch1Deg);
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
        telemetry.addData("Distance remaining in path", robot.follower.remainingDistance());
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
