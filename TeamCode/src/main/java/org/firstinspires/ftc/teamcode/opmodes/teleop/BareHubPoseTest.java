package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.test.PoseFilterTest;

// TEST ONLY, don't merge. PoseFilterTest with FakeHardware: the odometry should come out 2 in off at every point
@TeleOp(name = "Bare Hub Pose Test", group = "Test")
public class BareHubPoseTest extends PoseFilterTest {
    @Override
    public void init() {
        hardwareMap = FakeHardware.replace(hardwareMap, false);
        super.init();
    }
}
