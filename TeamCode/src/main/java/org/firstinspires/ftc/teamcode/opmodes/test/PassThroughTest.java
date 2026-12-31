package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Transfer;

import java.util.List;


// runs balls through the robot: intake -> transfer -> shooter. never touches the latches, turret or drivetrain, so
// they don't need to be in the robot configuration. the latches aren't held, so move them out of the way by hand
//
// a = shooter on / off
// left trigger (hold) = intake + front and back of the transfer, balls go all the way through
// right trigger (hold) = intake + front of the transfer, balls stop at the back
// right bumper (hold) = intake + transfer reverse
// dpad up/down = shooter velocity +/- step
@Configurable
@Config
@TeleOp
public class PassThroughTest extends OpMode {
    public static double velocity = 1400; // ticks/s
    public static double step = 50;       // ticks/s per dpad press
    public static double hoodPos = Shooter.closePos; // servo position, 0-1

    private List<LynxModule> hubs;
    private JoinedTelemetry joinedTelemetry;
    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private boolean shooterOn = false;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        if (gamepad1.dpadUpWasPressed()) velocity += step;
        if (gamepad1.dpadDownWasPressed()) velocity = Math.max(0, velocity - step);
        if (gamepad1.aWasPressed()) shooterOn = !shooterOn;

        // set every loop so changes in panels take effect live
        shooter.setHoodPos(hoodPos);
        if (shooterOn) shooter.setTargetVelocity(velocity);
        else shooter.stop();
        shooter.periodic();

        if (gamepad1.right_bumper) {
            intake.intakeReverse();
            transfer.transferReverse();
        } else if (gamepad1.left_trigger_pressed) {
            intake.intakeOn();
            transfer.transferOn();
        } else if (gamepad1.right_trigger_pressed) {
            intake.intakeOn();
            transfer.transferIntake();
        } else {
            intake.intakeOff();
            transfer.transferOff();
        }

        addTelemetry();
    }

    private void addTelemetry() {
        joinedTelemetry.addLine("A: shooter on/off, dpad up/down: velocity");
        joinedTelemetry.addLine("Left trigger: all the way through");
        joinedTelemetry.addLine("Right trigger: intake + front of transfer");
        joinedTelemetry.addLine("Right bumper: reverse");
        joinedTelemetry.addLine();
        joinedTelemetry.addData("Shooter", shooterOn ? "on" : "off");
        joinedTelemetry.addData("Set Velocity", velocity);
        joinedTelemetry.addData("Velocity", shooter.getVelocity());
        joinedTelemetry.addData("At Target", shooter.atTarget());
        joinedTelemetry.addData("Ball at front / back", transfer.ballAtFront() + " / " + transfer.ballAtBack());
        joinedTelemetry.addData("Transfer power front / back", transfer.getFrontPower() + " / " + transfer.getBackPower());
        joinedTelemetry.addLine(intake.getCurrent());
        joinedTelemetry.addLine(transfer.getCurrent());
        joinedTelemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        intake.intakeOff();
        transfer.transferOff();
    }
}
