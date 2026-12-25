package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;

// TEST ONLY, don't merge. BareHubLogTest for red
@TeleOp(name = "Bare Hub Red Log Test", group = "Test")
public class BareHubRedLogTest extends BareHubLogTest {
    public BareHubRedLogTest() {
        super(Alliance.RED);
    }
}
