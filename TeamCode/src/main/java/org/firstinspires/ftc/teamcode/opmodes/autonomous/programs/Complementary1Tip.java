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
import org.firstinspires.ftc.teamcode.commandbase.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.Complementary1TipPath;

// complementary start, 1 tip: leave and shoot the preloads, drop the flower mech and drive into the
// flower twice (back up and hit it again) to intake, shoot again, then park
// blue runs red's coordinates with the field turned 180, so both alliances use the same path
@Configurable
public class Complementary1Tip extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final Complementary1TipPath paths = new Complementary1TipPath();

    public static boolean trackTurret = false; // false: hold the turret at launchDeg instead of aiming from pose
    public static double launchDeg = 0;

    public static double latchDelayMs = 500; // latch opens, then the intake + transfer start after this (same as teleop)
    public static double launchMs = 4000;
    public static double aimTimeoutMs = 1500;
    public static double flowerDownMs = 500;
    public static double intakeMs = 1200;
    public static double flowerUpDelayMs = 1000;

    public Complementary1Tip(Alliance alliance) {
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

    // latch closed so balls stop at the transfer instead of going into the shooter
    private Command startIntake() {
        return Commands.instant(() -> {
            robot.latch.close();
            robot.feed();
        });
    }

    // keep intaking for intakeMs after the path ends
    private Command finishIntake() {
        return sequential(
                Commands.waitMs(intakeMs),
                Commands.instant(robot::intakeOff)
        );
    }

    public Command autoRoutine() {
        return sequential(
                // preloads
                follow(robot.follower, paths.leave()),
                launch(),

                // remove from the flower
                robot.flowerMech.down(),
                Commands.waitMs(flowerDownMs),
                startIntake(),
                follow(robot.follower, paths.intakeFromFlower()),
                // back up and hit the flower again to knock more pollen loose
                follow(robot.follower, paths.backUpFlower()),
                follow(robot.follower, paths.intakeFromFlower2()),
                finishIntake(),
                launch(),

                // park
                robot.turret.toTargetDegrees(0),
                Commands.instant(robot.shooter::stop),
                parallel(
                        follow(robot.follower, paths.park()),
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
