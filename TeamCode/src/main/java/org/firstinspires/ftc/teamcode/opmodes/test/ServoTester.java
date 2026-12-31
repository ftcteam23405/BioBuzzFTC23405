package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.function.DoubleSupplier;

// every servo on the robot. change a number in panels and that servo goes there.
// nothing moves at start: a servo stays off until its number is changed
@Configurable
@TeleOp
public class ServoTester extends LinearOpMode {

    public static double shooterLatchPos = 0.5, transferLatchPos = 0.5, flowerPos = 0.5, hoodPos = 0.9, lightPos = 0;

    // one number for both turret servos, because they're geared together and would fight at different positions.
    // deg from forward, positive = left. right only after TurretServoTuner has been run
    public static double turretDegrees = 0;

    private JoinedTelemetry joinedTelemetry;

    @Override
    public void runOpMode() throws InterruptedException {
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        TestedServo[] servos = {
                new TestedServo("shooterLatch", () -> shooterLatchPos),
                new TestedServo("latch", () -> transferLatchPos),
                new TestedServo("flower", () -> flowerPos),
                new TestedServo("hood", () -> hoodPos),
                new TestedServo("light", () -> lightPos),
                new TestedServo("turret1", () -> turretPosition(Turret.servo1Forward)),
                new TestedServo("turret2", () -> turretPosition(Turret.servo2Forward)),
        };
        for (TestedServo servo : servos) {
            // same range as Turret, or the same position would be a different angle here
            if (servo.name.startsWith("turret") && servo.servo instanceof ServoImplEx)
                ((ServoImplEx) servo.servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }

        while (opModeInInit()) {
            joinedTelemetry.addLine("Press start, then change a position in Panels to move that servo");
            for (TestedServo servo : servos) servo.show();
            joinedTelemetry.update();
        }

        for (TestedServo servo : servos) servo.startPosition = servo.position.getAsDouble();

        while (opModeIsActive()) {
            for (TestedServo servo : servos) {
                servo.update();
                servo.show();
            }
            joinedTelemetry.update();
        }
    }

    private static double turretPosition(double forward) {
        double degrees = Range.clip(turretDegrees, Turret.lowestAngle(), Turret.highestAngle());
        return forward + Turret.degreesToPosition(degrees);
    }

    private class TestedServo {
        final String name; // in the robot configuration
        final Servo servo; // null if it isn't in the robot configuration, so the others can still be tested
        final DoubleSupplier position;
        double startPosition;
        boolean moved = false;

        TestedServo(String name, DoubleSupplier position) {
            this.name = name;
            this.position = position;
            servo = hardwareMap.tryGet(Servo.class, name);
        }

        void update() {
            double now = position.getAsDouble();
            if (now != startPosition) moved = true;
            if (moved && servo != null) servo.setPosition(now);
        }

        void show() {
            joinedTelemetry.addData(name, servo == null ? "not in the robot configuration"
                    : moved ? String.valueOf(position.getAsDouble()) : "not moved yet");
        }
    }
}
