package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoControllerEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.ServoConfigurationType;

import org.firstinspires.ftc.teamcode.commandbase.util.PoseMath;
import org.firstinspires.ftc.teamcode.commandbase.util.ShootOnTheMove;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

// drives a made up robot past the goal with the real Turret, Shooter and ShootOnTheMove code, and works out where
// every ball would land. the motors, the drivetrain and the ball are simulated here from plain physics.
//
// it can't find mistakes in the shooter table: a ball shot standing still from a distance the table covers, with the
// flywheel and hood where the table puts them, always lands on the goal. everything past the ends of the table lands
// short or long, like on the robot. the balls have air drag, which ShootOnTheMove only corrects for on average
class SimulatedDrive {
    static final Pose GOAL = new Pose(57.5, 91);
    private static final double STEP = 0.001, LOOP = 0.02; // s, physics and robot code
    private static final double FEED_TIME = 0.15; // s, from feeding a ball to it leaving
    private static final double TURRET_TIME_CONSTANT = 0.08, FLYWHEEL_TIME_CONSTANT = 1.77; // s, flywheel measured on 2026-12-26
    // from the filmed shots. ShootOnTheMove has its own numbers for these
    private static final double EXIT_ANGLE_AT_80 = 69.5, EXIT_ANGLE_AT_94 = 64.5; // deg, by hood position
    private static final double HEIGHT_TO_HIVE = 39.2, DRAG = 0.0015; // in and 1/in
    private static final double HOOD_SPEED = 0.7; // servo position per second, guess

    static class Shot {
        double time, far, left;   // in past the goal and to the left of it, seen from the turret
        double x, y;              // where the ball left
        boolean ready;            // ShootOnTheMove said to shoot when it was fed
        String waitingFor;

        double miss() {
            return Math.hypot(far, left);
        }
    }

    // a motor whose speed follows its power, minus friction. same feedforward the robot code was tuned with
    private static class Motor {
        final double kS, kV, timeConstant;
        double power = 0, ticks = 0, velocity = 0;
        // the hub measures velocity over the last 50 ms and rounds it to 20 ticks/s
        private final double[] lastTicks = new double[50];
        private int steps = 0;

        Motor(double kS, double kV, double timeConstant) {
            this.kS = kS;
            this.kV = kV;
            this.timeConstant = timeConstant;
        }

        void step() {
            double top = Math.signum(power) * Math.max(0, Math.abs(power) - kS) / kV;
            velocity += (top - velocity) * STEP / timeConstant;
            lastTicks[steps++ % lastTicks.length] = ticks;
            ticks += velocity * STEP;
        }

        DcMotorEx device() {
            return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(), new Class[] {DcMotorEx.class},
                    (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "setPower":
                                power = (double) args[0];
                                return null;
                            case "getCurrentPosition":
                                return (int) Math.floor(ticks);
                            case "getVelocity":
                                double then = steps < lastTicks.length ? 0 : lastTicks[steps % lastTicks.length];
                                return 20.0 * Math.round((ticks - then) / 0.05 / 20);
                            default:
                                return null;
                        }
                    });
        }
    }

    final List<Shot> shots = new ArrayList<>();
    final ShootOnTheMove moving = new ShootOnTheMove();
    boolean compensate = true;
    private double turretTarget = 0, turretAngle = 0; // deg from forward
    private final Motor flywheel = new Motor(Shooter.kS, Shooter.kV, FLYWHEEL_TIME_CONSTANT);
    final Turret turret;
    final Shooter shooter;
    private double hoodTarget = Shooter.closePos, hood = Shooter.closePos;
    private final Random random = new Random(1);
    private double x, y, heading, vx, vy, omega;
    double seconds = 0;

    SimulatedDrive(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
        Shooter.kP = 0.0062; // tuned on the robot on 2026-12-26. with the old 0.0005 the flywheel takes seconds to get there
        Turret.clock = () -> Math.round(seconds * 1e9) + 1;

        HardwareMap hardware = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                if (name.startsWith("turretServo")) return type.cast(turretServo());
                if (name.equals("shooter1")) return type.cast(flywheel.device());
                if (type == Servo.class) return type.cast(Proxy.newProxyInstance(Servo.class.getClassLoader(),
                        new Class[] {Servo.class}, (proxy, method, args) -> {
                            if (method.getName().equals("setPosition")) hoodTarget = (double) args[0];
                            return null;
                        }));
                return type.cast(new AnalogInput(null, 0) {
                    @Override
                    public double getVoltage() {
                        double degrees = Turret.encoderForward + turretAngle * Turret.encoderPerTurret;
                        return ((degrees % 360 + 360) % 360) / 360 * Turret.maxVoltage;
                    }
                });
            }

            @Override
            public <T> List<T> getAll(Class<? extends T> type) {
                return Collections.emptyList();
            }
        };
        turret = new Turret(hardware);
        Turret.lead = TURRET_TIME_CONSTANT; // what TurretServoTuner would find
        shooter = new Shooter(hardware);
        shooter.closeHood();
        turret.startTracking();
        shooter.startTracking();
    }

    // both turret servos get the same angle, so it doesn't matter which one this is
    private ServoImplEx turretServo() {
        ServoControllerEx controller = (ServoControllerEx) Proxy.newProxyInstance(ServoControllerEx.class.getClassLoader(),
                new Class[] {ServoControllerEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("setServoPosition"))
                        turretTarget = ((double) args[1] - Turret.servo1Forward) / Turret.degreesToPosition(1);
                    return null;
                });
        return new ServoImplEx(controller, 0, new ServoConfigurationType());
    }

    // speeds up to this field velocity (in/s, in/s, deg/s) at this many in/s^2, keeps going for this many seconds
    // and feeds a ball every 0.25 s
    void drive(double toVx, double toVy, double toDegreesPerSecond, double acceleration, double duration) {
        double toOmega = Math.toRadians(toDegreesPerSecond);
        double turnAcceleration = Math.toRadians(360);
        double nextLoop = seconds, nextFeed = seconds + 0.25, end = seconds + duration;
        List<Shot> fed = new ArrayList<>();

        while (seconds < end) {
            double left = Math.hypot(toVx - vx, toVy - vy), change = Math.min(left, acceleration * STEP);
            if (left > 0) {
                vx += (toVx - vx) / left * change;
                vy += (toVy - vy) / left * change;
            }
            omega += Math.max(-turnAcceleration * STEP, Math.min(turnAcceleration * STEP, toOmega - omega));
            x += vx * STEP;
            y += vy * STEP;
            heading += omega * STEP;
            turretAngle += (turretTarget - turretAngle) * STEP / TURRET_TIME_CONSTANT;
            flywheel.step();
            hood += Math.max(-HOOD_SPEED * STEP, Math.min(HOOD_SPEED * STEP, hoodTarget - hood));

            if (seconds >= nextLoop) {
                nextLoop += LOOP;
                robotLoop();
            }
            if (seconds >= nextFeed) {
                nextFeed += 0.25;
                Shot shot = new Shot();
                shot.time = seconds + FEED_TIME;
                shot.waitingFor = String.join(", ", moving.waitingFor(turret, shooter));
                shot.ready = shot.waitingFor.isEmpty();
                fed.add(shot);
            }
            while (!fed.isEmpty() && seconds >= fed.get(0).time) shots.add(leave(fed.remove(0)));
            seconds += STEP;
        }
    }

    // the parts of Robot.periodic() that aim, with a slightly noisy pinpoint and no limelight
    private void robotLoop() {
        Pose pose = new Pose(x + noise(0.02), y + noise(0.02), heading + noise(0.0005));
        Velocity velocity = new Velocity(vx + noise(0.5), vy + noise(0.5), omega + noise(0.01));

        if (compensate) moving.update(pose, velocity, GOAL, turret, shooter, Turret.clock.getAsLong());
        else moving.off(turret, shooter);
        shooter.setVelocityFromDistance(pose, GOAL);
        shooter.periodic();
        turret.aim(pose, GOAL, Double.NaN);
        turret.periodic();
    }

    private double noise(double size) {
        return size * random.nextGaussian();
    }

    // flies the ball from where the turret is now until it comes down to the hive's height
    private Shot leave(Shot shot) {
        Pose center = PoseMath.offset(new Pose(x, y, heading), Turret.pivotForward, Turret.pivotLeft);
        double direction = heading + Math.toRadians(turretAngle);
        double tableDistance = shooter.getGoalDistance() + shooter.getDistanceOffset();
        // the turret's center is up to 1.5 in from the robot's, and the table is by the robot's
        double turretFromRobot = center.distance(GOAL) - new Pose(x, y).distance(GOAL);
        double inTable = Math.max(Shooter.minDistance(), Math.min(Shooter.maxDistance(), tableDistance));
        double exitSpeed = exitSpeed(inTable + turretFromRobot, Shooter.autoHood ? Shooter.hoodFor(inTable) : hood)
                * flywheel.velocity / shooter.getTargetVelocity();

        double[] landing = fly(exitSpeed, exitAngle(hood), direction,
                vx - omega * (center.y() - y), vy + omega * (center.x() - x));
        double missX = center.x() + landing[0] - GOAL.x(), missY = center.y() + landing[1] - GOAL.y();

        double toGoal = Math.atan2(GOAL.y() - center.y(), GOAL.x() - center.x());
        shot.far = missX * Math.cos(toGoal) + missY * Math.sin(toGoal);
        shot.left = -missX * Math.sin(toGoal) + missY * Math.cos(toGoal);
        shot.x = center.x();
        shot.y = center.y();
        return shot;
    }

    private static double exitAngle(double hood) {
        return Math.toRadians(EXIT_ANGLE_AT_80 + (hood - 0.80) / 0.14 * (EXIT_ANGLE_AT_94 - EXIT_ANGLE_AT_80));
    }

    // {x, y} in from where the ball left to where it comes down to the hive's height, with drag. it stops where it
    // starts falling if it never gets that high
    private static double[] fly(double speed, double angle, double direction, double turretVx, double turretVy) {
        double vx = speed * Math.cos(angle) * Math.cos(direction) + turretVx;
        double vy = speed * Math.cos(angle) * Math.sin(direction) + turretVy;
        double vz = speed * Math.sin(angle);
        double x = 0, y = 0, z = 0;
        while (vz > 0 || z > HEIGHT_TO_HIVE) {
            double slower = 1 - DRAG * Math.sqrt(vx * vx + vy * vy + vz * vz) * STEP;
            vx *= slower;
            vy *= slower;
            vz = vz * slower - 386.1 * STEP;
            x += vx * STEP;
            y += vy * STEP;
            z += vz * STEP;
        }
        return new double[] {x, y};
    }

    // in/s, the speed that lands a ball on the hive this far away with the hood at this position
    private static double exitSpeed(double distance, double hood) {
        double low = 0, high = 1000;
        for (int i = 0; i < 30; i++) {
            double speed = (low + high) / 2;
            if (fly(speed, exitAngle(hood), 0, 0, 0)[0] < distance) low = speed;
            else high = speed;
        }
        return high;
    }
}
