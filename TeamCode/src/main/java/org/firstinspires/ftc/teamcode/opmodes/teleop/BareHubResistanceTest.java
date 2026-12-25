package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.test.ResistanceTest;

// TEST ONLY, don't merge. ResistanceTest with FakeHardware
@TeleOp(name = "Bare Hub Resistance Test", group = "Test")
public class BareHubResistanceTest extends ResistanceTest {
    @Override
    public void runOpMode() {
        hardwareMap = FakeHardware.replace(hardwareMap, false);
        super.runOpMode();
    }
}
