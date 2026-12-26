package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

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
// it can't find mistakes in the shooter table or the exit angle: a ball shot standing still from a distance the table
// covers always lands on the goal. everything past the ends of the table lands short or long, like on the robot
class SimulatedDrive {
    static final Pose GOAL = new Pose(57.5, 91);
    private static final double STEP = 0.001, LOOP = 0.02; // s, physics and robot code
    private static final double FEED_TIME = 0.15; // s, from feeding a ball to it leaving
    private static final double TURRET_TIME_CONSTANT = 0.08, FLYWHEEL_TIME_CONSTANT = 0.4; // s, guesses
    private static final double EXIT_ANGLE_DEGREES = 62.8, HEIGHT_TO_HIVE = 36; // the real ones, ShootOnTheMove has its own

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
    private final Motor turretMotor = new Motor(Turret.kS, Turret.kV, TURRET_TIME_CONSTANT);
    private final Motor flywheel = new Motor(Shooter.kS, Shooter.kV, FLYWHEEL_TIME_CONSTANT);
    final Turret turret;
    final Shooter shooter;
    private final Random random = new Random(1);
    private double x, y, heading, vx, vy, omega;
    double seconds = 0;

    SimulatedDrive(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
        Turret.clock = () -> Math.round(seconds * 1e9) + 1;

        HardwareMap hardware = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                if (name.equals("turret")) return type.cast(turretMotor.device());
                if (name.equals("shooter1")) return type.cast(flywheel.device());
                if (type == Servo.class) return type.cast(Proxy.newProxyInstance(Servo.class.getClassLoader(),
                        new Class[] {Servo.class}, (proxy, method, args) -> null));
                return type.cast(new AnalogInput(null, 0) {
                    @Override
                    public double getVoltage() { // facing forward
                        return Turret.encoderOffset / 360 * Turret.maxVoltage;
                    }
                });
            }

            @Override
            public <T> List<T> getAll(Class<? extends T> type) {
                return Collections.emptyList();
            }
        };
        turret = new Turret(hardware);
        turret.resync(); // the zero is static, so it's still there from the last drive
        shooter = new Shooter(hardware);
        turret.startTracking();
        shooter.startTracking();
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
            turretMotor.step();
            flywheel.step();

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
        double direction = heading + Math.toRadians(Turret.ticksToDegrees(-turretMotor.ticks));
        double tableDistance = shooter.getGoalDistance() + shooter.getDistanceOffset();
        // the turret's center is up to 1.5 in from the robot's, and the table is by the robot's
        double turretFromRobot = center.distance(GOAL) - new Pose(x, y).distance(GOAL);
        double exitSpeed = exitSpeed(clampToTable(tableDistance) + turretFromRobot)
                * flywheel.velocity / shooter.getTargetVelocity();

        double angle = Math.toRadians(EXIT_ANGLE_DEGREES);
        double up = exitSpeed * Math.sin(angle);
        double airTime = (up + Math.sqrt(Math.max(0, up * up - 2 * 386.1 * HEIGHT_TO_HIVE))) / 386.1;
        double ballVx = exitSpeed * Math.cos(angle) * Math.cos(direction) + vx - omega * (center.y() - y);
        double ballVy = exitSpeed * Math.cos(angle) * Math.sin(direction) + vy + omega * (center.x() - x);
        double missX = center.x() + ballVx * airTime - GOAL.x(), missY = center.y() + ballVy * airTime - GOAL.y();

        double toGoal = Math.atan2(GOAL.y() - center.y(), GOAL.x() - center.x());
        shot.far = missX * Math.cos(toGoal) + missY * Math.sin(toGoal);
        shot.left = -missX * Math.sin(toGoal) + missY * Math.cos(toGoal);
        shot.x = center.x();
        shot.y = center.y();
        return shot;
    }

    private static double clampToTable(double distance) {
        double step = distance < 65 ? 0.1 : -0.1;
        while (!Shooter.tableCovers(distance)) distance += step;
        return distance;
    }

    // in/s, the speed that lands a ball on the hive this far away
    private static double exitSpeed(double distance) {
        double angle = Math.toRadians(EXIT_ANGLE_DEGREES);
        double airTime = Math.sqrt(2 * (distance * Math.tan(angle) - HEIGHT_TO_HIVE) / 386.1);
        return distance / (airTime * Math.cos(angle));
    }
}
