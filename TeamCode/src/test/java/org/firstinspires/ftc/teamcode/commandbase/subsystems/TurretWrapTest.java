package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

import org.firstinspires.ftc.teamcode.commandbase.util.ServoWrapCheck.State;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.Random;

// runs the real Turret on a simulated one: two servos that only know their angle within one turn, the gears, the
// encoder, and noisy wires. turning the simulated turret too far makes the servos drive the wrong way, like the real ones
public class TurretWrapTest {
    private static final double LOOP = 0.02; // s
    private static final double SERVO_SPEED = 600; // deg/s

    private final Random random = new Random(1);
    private long nanos = 1;
    private double angle = 0; // where the turret really is, deg from forward
    private final double[] position = new double[2];
    private final boolean[] on = new boolean[2];
    private double encoderSlip = 0, noise = 0.004; // deg, V
    private boolean badReading = false;

    @Before
    public void setUp() {
        Turret.clock = () -> nanos;
        Turret.feedbackForward = 170;
        Turret.encoderForward = 300;
        Turret.servo1Forward = Turret.servo2Forward = 0.5 - 10.0 / 350;
    }

    @After
    public void restore() {
        Turret.clock = System::nanoTime;
        Turret.feedbackForward = -1;
        Turret.encoderForward = 232.7;
        Turret.servo1Forward = Turret.servo2Forward = 0.5;
    }

    private static double turn(double degrees) {
        return ((degrees % 360) + 360) % 360;
    }

    private double servoAngle() {
        return turn(170 + angle * 97 / 53 * 20 / 48);
    }

    private double volts(int port) {
        if (badReading) return 1.234;
        double v = port == 0 ? servoAngle() / 360 * 3.3 : turn(300 + encoderSlip + angle * 97 / 53) / 360 * 3.2;
        return Math.max(0, v + noise * random.nextGaussian());
    }

    private Turret turret() {
        ServoControllerEx servos = (ServoControllerEx) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{ServoControllerEx.class}, (p, method, args) -> {
                    switch (method.getName()) {
                        case "setServoPosition":
                            position[(int) args[0]] = (double) args[1];
                            on[(int) args[0]] = true;
                            break;
                        case "setServoPwmDisable":
                            on[(int) args[0]] = false;
                    }
                    return null;
                });
        AnalogInputController analog = (AnalogInputController) Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[]{AnalogInputController.class}, (p, method, args) ->
                        method.getName().equals("getAnalogInputVoltage") ? volts((int) args[0]) : 3.3);
        ServoConfigurationType type = new ServoConfigurationType();
        return new Turret(new ServoImplEx(servos, 0, type), new ServoImplEx(servos, 1, type),
                new AnalogInput(analog, 0), new AnalogInput(analog, 1));
    }

    private void run(Turret turret, double seconds) {
        for (double t = 0; t < seconds; t += LOOP) {
            nanos += (long) (LOOP * 1e9);
            turret.periodic();
            assertEquals("both servos on or both off", on[0], on[1]);
            if (!on[0]) continue;
            assertEquals(position[0], position[1], 1e-9);
            // position mode: goes to the position inside its own turn, whichever turn that is
            double error = 180 + (position[0] - 0.5) * 350 - servoAngle();
            double most = SERVO_SPEED * LOOP;
            angle += Math.max(-most, Math.min(most, error)) * 48 / 20 * 53 / 97;
        }
    }

    @Test
    public void rightAngleAndMovesFromAnywhereInRange() {
        for (double start = -205; start <= 205; start += 5) {
            angle = start;
            Turret turret = turret();
            run(turret, 0.2);
            assertEquals(State.OK, turret.getCheckState());
            assertEquals(start, turret.getAngle(), 1.5);
            assertFalse("moved before it got a target", on[0]);
            turret.setTargetDegrees(-start);
            run(turret, 1.5);
            assertEquals(-start, angle, 1);
            assertTrue(turret.atTarget());
        }
    }

    @Test
    public void neverMovesWhileWrappedAndNeedsNoNewForward() {
        for (int side = -1; side <= 1; side += 2) {
            for (double past = 260; past < 600; past += 7) {
                angle = side * past;
                Turret turret = turret();
                turret.setTargetDegrees(30);
                for (int i = 0; i < 100; i++) {
                    run(turret, LOOP);
                    assertFalse("moved at " + angle, on[0]);
                }
                assertEquals(State.WRAPPED, turret.getCheckState());
                assertEquals(angle, turret.getAngle(), 1.5);
                assertFalse(turret.atTarget());
                assertTrue(turret.getWarning(), turret.getWarning().contains(side > 0 ? "to the right" : "to the left"));

                while (Math.abs(angle) > 3) { // turned back by hand
                    angle -= side * 3;
                    run(turret, LOOP);
                    assertEquals(on[0], turret.getCheckState() == State.OK);
                    if (on[0]) break;
                }
                run(turret, 2.5);
                assertNull(turret.getWarning());
                assertEquals("didn't go to the target by itself", 30, angle, 1);
            }
        }
    }

    // turned with the servos off between two checks, like between matches with the opmode in init
    @Test
    public void noticesAWrapWhileRunning() {
        Turret turret = turret();
        turret.setTargetDegrees(0);
        run(turret, 0.5);
        turret.stop();
        while (angle < 300) {
            angle += 4;
            run(turret, LOOP);
        }
        run(turret, 0.2);
        turret.setTargetDegrees(0);
        run(turret, 1);
        assertEquals(State.WRAPPED, turret.getCheckState());
        assertEquals(300, angle, 0.01);
    }

    @Test
    public void oneBadReadingDoesNotTurnItOff() {
        Turret turret = turret();
        turret.setTargetDegrees(100);
        run(turret, 1);
        badReading = true;
        run(turret, 3 * LOOP);
        assertTrue(on[0]);
        assertEquals(100, turret.getAngle(), 1.5);
        badReading = false;
        run(turret, 1);
        assertEquals(State.OK, turret.getCheckState());
        assertEquals(100, angle, 1);
    }

    @Test
    public void doesNotMoveWhenTheSensorsDisagreeOrForwardIsNotSet() {
        encoderSlip = 36;
        Turret turret = turret();
        turret.setTargetDegrees(50);
        run(turret, 2);
        assertEquals(State.NO_MATCH, turret.getCheckState());
        assertEquals(0, angle, 0);
        assertNotNull(turret.getWarning());

        encoderSlip = 0;
        Turret.feedbackForward = -1;
        turret = turret();
        turret.setTargetDegrees(50);
        run(turret, 2);
        assertEquals(0, angle, 0);
        assertNotNull(turret.getWarning());
    }

    // the robot spins in place twice each way: the turret follows, and swings a full turn at a limit
    @Test
    public void tracksTheGoalWhileTheRobotSpins() {
        noise = 0;
        Turret turret = turret();
        turret.setAimSource(Turret.AimSource.ODOMETRY);
        run(turret, 0.2);
        turret.startTracking();
        Pose goal = new Pose(100, 0, 0);
        for (int direction = -1; direction <= 1; direction += 2) {
            for (double heading = 0; heading < 720; heading += 1) {
                Pose robot = new Pose(0, 0, Math.toRadians(direction * heading));
                turret.aim(robot, goal, Double.NaN);
                run(turret, LOOP);
                assertTrue("went to " + angle, Math.abs(angle) < 209);
                assertEquals(State.OK, turret.getCheckState());
            }
            double aim = Turret.angleTo(new Pose(0, 0, 0), goal);
            assertEquals(0, Math.sin(Math.toRadians((angle - aim) / 2)), 0.02);
        }
        assertTrue("wraps " + turret.getWraps(), turret.getWraps() >= 2 && turret.getWraps() <= 5);
    }

    @Test
    public void settingForwardWithOneServoAtATime() {
        Turret.feedbackForward = -1;
        Turret.encoderForward = 0;
        angle = 12;
        Turret turret = turret();
        run(turret, 0.1);
        assertEquals(position1At(12), turret.estimateServo1Position(), 0.005);

        turret.moveOneServo(1, position1At(0));
        nanos += 1;
        turret.periodic();
        assertTrue(on[0] && !on[1]);
        angle = 0;
        noise = 0;
        turret.periodic();
        turret.saveForward();
        turret.moveOneServo(2, 0.55);
        turret.periodic();
        assertTrue(on[1] && !on[0]);
        turret.saveForward();

        assertEquals(position1At(0), Turret.servo1Forward, 1e-9);
        assertEquals(0.55, Turret.servo2Forward, 1e-9);
        assertEquals(170, Turret.feedbackForward, 0.01);
        assertEquals(300, Turret.encoderForward, 0.01);
    }

    private static double position1At(double degrees) {
        return 0.5 + (170 + degrees * 97 / 53 * 20 / 48 - 180) / 350;
    }
}
