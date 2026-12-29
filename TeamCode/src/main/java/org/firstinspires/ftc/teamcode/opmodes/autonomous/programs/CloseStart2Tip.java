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
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.CloseStart2TipPath;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// close start, 2 tip: shoot the preloads, intake along the wall, cross the field and shoot, drop the flower
// mech and hit the flower twice to intake, shoot again, then park
// blue runs red's coordinates with the field turned 180, so both alliances use the same path
@Configurable
public class CloseStart2Tip extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final CloseStart2TipPath paths = new CloseStart2TipPath();

    public static double launch1Deg = -90;
    public static double launch2Deg = 167; // turret limit is +/-180, goal is ~+167 from goAcross2End
    public static double launch3Deg = -165;

    public static double intakePathSpeed = 0.3;
    public static double shooterVelocity = 1400; // ticks/s, fixed for now instead of distance tracking

    public static double latchDelayMs = 500;
    public static double launchMs = 4000;
    public static double aimTimeoutMs = 1500;
    public static double intakeMs = 1200;
    public static double flowerDownMs = 500;
    public static double flowerUpDelayMs = 300;

    public static double spinUpTime = 2000;

    public CloseStart2Tip(Alliance alliance) {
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


    private Command startIntake() {
        return Commands.instant(() -> {
            robot.latch.close();
            robot.feed();
        });
    }


    private Command finishIntake() {
        return sequential(
                Commands.waitMs(intakeMs),
                Commands.instant(robot::intakeOff)
        );
    }

    public Command autoRoutine() {
        return sequential(
                // preloads
                Commands.waitMs(spinUpTime),
                launch(),

                // intake along the wall, swing the turret for the next shot on the way
                startIntake(),
                parallel(
                        follow(robot.follower, paths.intake().with(Constants.foresightConfig.maxPathSpeed.at(intakePathSpeed))),
                        robot.turret.toTargetDegrees(launch2Deg)
                ),
                finishIntake(),

                // cross the field and shoot
                follow(robot.follower, paths.goAcross1()),
                follow(robot.follower, paths.goAcross2()),
                robot.flowerMech.down(),
                launch(),

                // flower: drop the mech, hit it, back up, hit it again
                robot.turret.toTargetDegrees(launch3Deg),
                startIntake(),
                follow(robot.follower, paths.goToFlower()),
                follow(robot.follower, paths.backUpFlower()),
                follow(robot.follower, paths.goToFlower2()),
                finishIntake(),
                launch(),

                // park
                robot.turret.toTargetDegrees(0),
                Commands.instant(robot.shooter::stop),
                parallel(
                        sequential(
                                follow(robot.follower, paths.park1()),
                                follow(robot.follower, paths.newMove())
                        ),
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
        telemetry.addLine(robot.follower.debug().drivetrain().toString());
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
