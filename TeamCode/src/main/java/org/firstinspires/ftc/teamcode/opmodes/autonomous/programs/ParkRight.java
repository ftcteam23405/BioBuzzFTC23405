package org.firstinspires.ftc.teamcode.opmodes.autonomous.programs;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commandbase.Robot;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing.ParkRightPath;

public class ParkRight extends OpMode {

    Robot robot;
    final Alliance alliance;

    private final ParkRightPath paths = new ParkRightPath();

    public ParkRight(Alliance alliance) {
        this.alliance = alliance;
    }

    public Command autoRoutine() {
        return follow(robot.follower, paths.park());
    }

    @Override
    public void init() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, alliance);
        robot.setPose(paths.startPose);
        robot.transferLatch.close();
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
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.setEnd();
        Scheduler.reset();
    }
}
