package org.firstinspires.ftc.teamcode.opmodes.autonomous.programs;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.SounderBotsComplementPath;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// path-only auto to run alongside SounderBots, no mechanisms: drive the intake path, then park down the wall
// blue runs red's coordinates with the field turned 180, so both alliances use the same path
@Configurable
public class SounderBotsComplementAuto extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final SounderBotsComplementPath paths = new SounderBotsComplementPath();

    public static double intakePathSpeed = 0.7;

    public SounderBotsComplementAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    public Command autoRoutine() {
        return sequential(
                follow(robot.follower, paths.intake().with(Constants.foresightConfig.maxPathSpeed.at(intakePathSpeed))),
                follow(robot.follower, paths.park2())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, alliance);
        robot.setPose(paths.startPose);
    }

    @Override
    public void start() {
        Scheduler.schedule(autoRoutine());
    }

    @Override
    public void loop() {
        Scheduler.execute();
        robot.periodic();
        telemetry.addData("X", robot.follower.pose().x());
        telemetry.addData("Y", robot.follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Follower Mode", robot.follower.mode());
        telemetry.addData("Path completion", robot.follower.completion());
        telemetry.addData("Distance remaining in path", robot.follower.remainingDistance());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.setEnd();
        Scheduler.reset();
    }
}
