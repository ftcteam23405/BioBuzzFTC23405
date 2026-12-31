package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Light;

// tests only the ball sensors and the intake light ("light"). the light follows the front sensor ("laserFront"),
// the back one ("laserBack") is only shown. no motors are touched,
// so you can push a ball past the sensor by hand and watch the light + telemetry.
//
// A: toggle manual light mode (ignore the sensor, light is driven by the buttons below)
//   in manual mode: X = full color, B = default color
@Configurable
@TeleOp(name = "Light Sensor Tester", group = "test")
public class LightSensorTester extends LinearOpMode {

    // flip if the sensor reads true when there is NO ball
    public static boolean invertSensor = false;

    @Override
    public void runOpMode() throws InterruptedException {
        DigitalChannel laser = hardwareMap.get(DigitalChannel.class, "laserFront");
        laser.setMode(DigitalChannel.Mode.INPUT);
        DigitalChannel laserBack = hardwareMap.get(DigitalChannel.class, "laserBack");
        laserBack.setMode(DigitalChannel.Mode.INPUT);
        Light light = new Light(hardwareMap);

        boolean manual = false;
        boolean manualFull = false;
        boolean lastA = false;

        boolean lastDetected = false;
        int detections = 0;
        ElapsedTime sinceChange = new ElapsedTime();
        double lastHeldSec = 0;

        telemetry.addLine("Ready. Pass a ball by the sensor after start.");
        telemetry.update();
        waitForStart();
        sinceChange.reset();

        while (opModeIsActive()) {
            boolean raw = laser.getState();
            boolean detected = raw != invertSensor;

            // count rising edges and track how long each state lasted
            if (detected != lastDetected) {
                if (detected) detections++;
                else lastHeldSec = sinceChange.seconds();
                sinceChange.reset();
                lastDetected = detected;
            }

            if (gamepad1.a && !lastA) manual = !manual;
            lastA = gamepad1.a;

            if (manual) {
                if (gamepad1.x) manualFull = true;
                if (gamepad1.b) manualFull = false;
                if (manualFull) light.toFull();
                else light.notFull();
            } else {
                if (detected) light.toFull();
                else light.notFull();
            }

            telemetry.addData("Mode", manual ? "MANUAL (X full / B default)" : "SENSOR");
            telemetry.addData("Ball detected", detected ? "YES" : "no");
            telemetry.addData("Raw sensor state", raw);
            telemetry.addData("Raw back sensor state", laserBack.getState());
            telemetry.addData("Invert sensor", invertSensor);
            telemetry.addData("Light", (manual ? manualFull : detected)
                    ? "FULL (" + Light.intakeFullColor + ")"
                    : "DEFAULT (" + Light.defaultColor + ")");
            telemetry.addData("Detections", detections);
            telemetry.addData("Current state for", "%.2f s", sinceChange.seconds());
            telemetry.addData("Last ball held for", "%.2f s", lastHeldSec);
            telemetry.update();
        }
    }
}
