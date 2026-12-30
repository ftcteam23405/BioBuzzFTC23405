package org.firstinspires.ftc.teamcode.tuning;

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

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.Random;

// runs the real tuner and the real Turret on a simulated turret with made up horn angles, range, play and delay, and
// checks that the tuner finds them
public class TurretServoTunerTest {
    private static final double LOOP = 0.015; // s
    private static final double TURRET_PER_SERVO = 48.0 / 20 * 53 / 97;

    // the simulated turret
    private double range = 341, middle1 = 0.53, middle2 = 0.515; // servo deg per position, positions at forward
    private double play = 1.5, delay = 0.08, encoderAtForward = 77; // turret deg, s, encoder deg
    private int encoderWay = 1, servoWay = 1;
    private boolean jammed = false;

    private final Random random = new Random(3);
    private long nanos = 1;
    private double angle = 4, gears = 4;
    private final double[] servo = {4, 4}, position = new double[2]; // where each servo holds the turret, deg
    private final boolean[] on = new boolean[2];

    private Turret turret;
    private TurretServoTuner tuner;

    @Before
    public void setUp() {
        TurretServoTuner.clock = () -> nanos;
        Turret.setClockForTests(() -> nanos);
        ServoControllerEx servos = proxy(ServoControllerEx.class, (name, args) -> {
            if (name.equals("setServoPosition")) {
                position[(int) args[0]] = (double) args[1];
                on[(int) args[0]] = true;
            } else if (name.equals("setServoPwmDisable")) {
                on[(int) args[0]] = false;
            }
            return null;
        });
        AnalogInputController analog = proxy(AnalogInputController.class, (name, args) -> {
            double deg = ((encoderAtForward + encoderWay * angle * 97 / 53) % 360 + 720) % 360;
            return name.equals("getAnalogInputVoltage") ? Math.max(0, deg / 360 * 3.2 + 0.003 * random.nextGaussian()) : 3.3;
        });
        ServoConfigurationType type = new ServoConfigurationType();
        turret = new Turret(new ServoImplEx(servos, 0, type), new ServoImplEx(servos, 1, type), new AnalogInput(analog, 0));
        tuner = new TurretServoTuner();
        tuner.begin(turret, proxy(Telemetry.class, (name, args) -> null));
    }

    @After
    public void restore() {
        TurretServoTuner.clock = System::nanoTime;
        Turret.setClockForTests(System::nanoTime);
        Turret.servoRange = 350;
        Turret.servo1Forward = Turret.servo2Forward = 0.5;
        Turret.servosReversed = Turret.encoderReversed = false;
        Turret.encoderForward = 232.7;
        Turret.lead = 0;
    }

    private interface Answer {
        Object to(String method, Object[] args);
    }

    private <T> T proxy(Class<T> type, Answer answer) {
        return type.cast(Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{type},
                (p, method, args) -> answer.to(method.getName(), args)));
    }

    private void moveTime() {
        nanos += (long) (LOOP * 1e9);
        if (jammed) return;
        double sum = 0;
        for (int i = 0; i < 2; i++) {
            if (!on[i]) continue;
            double goal = servoWay * (position[i] - (i == 0 ? middle1 : middle2)) * range * TURRET_PER_SERVO;
            double most = 700 * LOOP;
            servo[i] += Math.max(-most, Math.min(most, (goal - servo[i]) * (1 - Math.exp(-LOOP / delay))));
            sum += servo[i];
        }
        int powered = (on[0] ? 1 : 0) + (on[1] ? 1 : 0);
        if (powered > 0) gears = sum / powered; // two that disagree hold it in between
        for (int i = 0; i < 2; i++) if (!on[i]) servo[i] = gears;
        angle = Math.max(gears - play / 2, Math.min(gears + play / 2, angle));
    }

    private void tune() {
        for (int i = 0; i < 60; i++) loop();
        // the driver's part: jog until it faces forward
        for (int i = 0; i < 60 && Math.abs(angle) > 0.6; i++) {
            tuner.moveForward(angle > 0 ? -1 : 1);
            for (int j = 0; j < 40; j++) loop();
        }
        tuner.measure();
        for (double t = 0; t < 120 && !tuner.isDone(); t += LOOP) {
            loop();
            assertTrue("went to " + angle, Math.abs(angle) < 182);
        }
        assertTrue(tuner.isDone());
    }

    private void loop() {
        tuner.update();
        moveTime();
    }

    private void checkFound() {
        tune();
        assertNull(tuner.getProblem());
        assertEquals(range, Turret.servoRange, 2);
        assertEquals("the servos still push against each other", middle2 - middle1,
                Turret.servo2Forward - Turret.servo1Forward, 0.3 / 350 / TURRET_PER_SERVO * 2);
        assertEquals(encoderWay < 0, Turret.encoderReversed);
        assertEquals(delay, Turret.lead, 0.025);

        // and with those values it really goes where it's told
        for (double target : new double[]{0, 150, -150, 180, -180, 35}) {
            turret.setTargetDegrees(target);
            run(2);
            assertEquals(target, angle, 2);
            assertEquals(angle, turret.getAngle(), 1.5); // forward is only as good as the driver's 1 deg steps
            assertTrue("at " + angle + " for " + target, turret.atTarget());
        }
    }

    private void run(double seconds) {
        for (double t = 0; t < seconds; t += LOOP) {
            turret.periodic();
            moveTime();
        }
    }

    @Test
    public void findsTheValues() {
        checkFound();
    }

    @Test
    public void findsTheValuesWithTheEncoderTheOtherWay() {
        encoderWay = -1;
        range = 352;
        middle1 = 0.49;
        middle2 = 0.51;
        delay = 0.05;
        checkFound();
    }

    @Test
    public void findsTheValuesWithTheServosTheOtherWay() {
        servoWay = -1;
        Turret.servosReversed = true;
        checkFound();
    }

    @Test
    public void stopsWhenTheTurretIsStuck() {
        for (int i = 0; i < 60; i++) loop();
        tuner.measure();
        jammed = true;
        for (int i = 0; i < 200; i++) loop();
        assertNotNull(tuner.getProblem());
        assertFalse(on[0] || on[1]);
        assertEquals(350, Turret.servoRange, 0);
    }

    @Test
    public void leadKeepsItOnTheGoalWhileTheRobotTurns() {
        tune();
        turret.setAimSource(Turret.AimSource.ODOMETRY);
        double found = Turret.lead;
        double without = worstWhileTurning(0), with = worstWhileTurning(found);
        assertTrue(with + " with lead, " + without + " without", with < 2.5 && without > 5);
    }

    private double worstWhileTurning(double lead) {
        Turret.lead = lead;
        turret.setTargetDegrees(0);
        run(1.5);
        turret.startTracking();
        Pose goal = new Pose(100, 0, 0);
        double worst = 0;
        for (double t = 0; t < 1.5; t += LOOP) {
            Pose robot = new Pose(0, 0, Math.toRadians(90 * t));
            turret.aim(robot, goal, Double.NaN);
            turret.periodic();
            if (t > 0.5) worst = Math.max(worst, Math.abs(angle - Turret.angleTo(robot, goal)));
            moveTime();
        }
        return worst;
    }

    // holds at the limit until the goal is 5 deg past it, swings around once, and doesn't swing back until the goal is
    // 5 deg past the other limit
    @Test
    public void swingsAroundAt180() {
        Turret.servo1Forward = middle1;
        Turret.servo2Forward = middle2;
        Turret.servoRange = range;
        Turret.encoderForward = encoderAtForward;
        turret.setAimSource(Turret.AimSource.ODOMETRY);
        turret.setTargetDegrees(170);
        run(1.5);
        turret.startTracking();
        for (int side = 1; side >= -1; side -= 2) {
            int wraps = turret.getWraps();
            for (double goal : new double[]{175, 181, 184, 179, 184}) {
                aimAt(side * goal);
                assertEquals(side * Math.min(goal, 180), angle, 2);
            }
            assertEquals(wraps, turret.getWraps());
            aimAt(side * 186);
            assertEquals(-side * 174, angle, 2);
            for (double goal : new double[]{179, 184, 177, 186}) aimAt(side * goal);
            assertEquals(wraps + 1, turret.getWraps());
        }
    }

    // the goal sits still at this angle from the robot for 2 s
    private void aimAt(double degrees) {
        double turn = Math.toRadians(degrees);
        Pose robot = new Pose(0, 0, 0);
        Pose goal = new Pose(Turret.pivotForward + 100 * Math.cos(turn), Turret.pivotLeft + 100 * Math.sin(turn), 0);
        for (double t = 0; t < 2; t += LOOP) {
            turret.aim(robot, goal, Double.NaN);
            run(LOOP / 2);
        }
    }

    // a servo turned past its range by hand goes a full servo turn away from the target
    @Test
    public void turnsOffAfterAWrap() {
        Turret.servo1Forward = middle1;
        Turret.servo2Forward = middle2;
        Turret.servoRange = range;
        Turret.encoderForward = encoderAtForward;
        turret.setTargetDegrees(20);
        run(3);
        assertNull(turret.getWarning());

        encoderAtForward += 144; // what the encoder shows one servo turn away
        run(3);
        assertNotNull(turret.getWarning());
        assertFalse(on[0] || on[1]);
        assertFalse(turret.atTarget());
    }
}
