package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;

// TEST ONLY, don't merge. the real blue teleop with FakeHardware, driving in a circle with the shooter on
@TeleOp(name = "Bare Hub Log Test", group = "Test")
public class BareHubLogTest extends Teleop {
    public BareHubLogTest() {
        this(Alliance.BLUE);
    }

    BareHubLogTest(Alliance alliance) {
        super(alliance);
    }

    @Override
    public void init() {
        hardwareMap = FakeHardware.replace(hardwareMap, true);
        super.init();
    }

    @Override
    public void start() {
        super.start();
        robot.shooter.setTargetVelocity(shooterVelocity);
    }

    @Override
    public void loop() {
        gamepad1.left_trigger_pressed = getRuntime() % 4 > 2.5; // shoots for 1.5 s, every 4 s
        super.loop();
    }
}
