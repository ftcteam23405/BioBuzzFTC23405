package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

// drivetrain only teleop, no Robot class. just the pedro follower from Constants
// gamepad1: left stick = drive, right stick x = turn, start = reset heading,
// back = toggle field / robot centric, left bumper (hold) = slow mode
@Configurable
@TeleOp(name = "Drivetrain Teleop", group = "test")
public class DrivetrainTeleop extends OpMode {

    public static double fullSpeed = 1.0;
    public static double slowSpeed = 0.4;

    private Follower follower;
    private List<LynxModule> hubs;
    private JoinedTelemetry joinedTelemetry;

    private boolean fieldCentric = true;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(70.5, 70.5, 0));

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void init_loop() {
        clearBulkCache();
        follower.update();

        joinedTelemetry.addData("Pose", follower.pose().toString());
        joinedTelemetry.update();
    }

    @Override
    public void loop() {
        clearBulkCache();
        follower.update();

        if (gamepad1.startWasPressed())
            follower.setPose(follower.pose().withHeading(0));

        if (gamepad1.backWasPressed())
            fieldCentric = !fieldCentric;

        double speed = gamepad1.left_bumper ? slowSpeed : fullSpeed;
        double forward = -gamepad1.left_stick_y * speed;
        double strafe = -gamepad1.left_stick_x * speed;
        double turn = -gamepad1.right_stick_x * speed;

        DrivePowers powers = fieldCentric
                ? ManualDrive.fieldCentric(forward, strafe, turn, follower.pose().heading())
                : new DrivePowers(forward, strafe, turn);
        follower.manual(powers);

        joinedTelemetry.addData("Mode", fieldCentric ? "Field Centric" : "Robot Centric");
        joinedTelemetry.addData("Slow Mode", gamepad1.left_bumper);
        joinedTelemetry.addData("Pose", follower.pose().toString());
        joinedTelemetry.update();
    }

    @Override
    public void stop() {
        follower.manual(DrivePowers.zero());
    }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
