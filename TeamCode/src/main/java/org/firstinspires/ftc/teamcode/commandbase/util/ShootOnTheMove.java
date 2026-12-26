package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.ArrayList;
import java.util.List;

// shooting while driving, with a fixed hood. the ball leaves with the turret's velocity added to it, so we shoot at
// aimPoint = goal - turret velocity * flight time, as if the robot was standing still. the height and flight time
// of that shot stay the same, so the hood doesn't have to move.
//
// the turret filter and the shooter's distance keep using the real goal, so limelight corrections still work. only
// the difference between the goal and the aim point is added, with turret.setAimOffset() and
// shooter.setDistanceOffset()
@Config
@Configurable
public class ShootOnTheMove {
    // flight time comes from the shot itself: the ball leaves at exitAngleDegrees and comes down on the hive
    // heightToHive above where it left. 36 in is a guess, and the angle is what makes a 67 in shot take the ~0.7 s we
    // timed. measure both from video (Shot Lab gives the exit angle)
    public static double exitAngleDegrees = 62.8; // up from the floor
    public static double heightToHive = 36;       // in
    public static double flightTimeScale = 1;     // measured flight time / calculated. air drag makes it more than 1

    // s, from reading the robot's position to the turret and flywheel acting on it. not the time the ball takes to
    // reach the flywheel: the turret keeps tracking during that
    public static double aimDelay = 0.03;
    public static double velocitySmoothing = 0.4; // 0..1, low pass on the robot velocity (1 = raw, lower = smoother)
    public static boolean velocityRobotFrame = false; // true if follower.velocity() comes back robot centric

    // only shoot while all of these are true
    public static double maxTurretError = 2;      // deg
    public static double maxFlywheelError = 30;   // ticks/s
    public static double maxTurnRate = 120;       // deg/s
    public static double maxAcceleration = 60;    // in/s^2
    public static double maxSpeed = 0;            // in/s, 0 = no limit

    private static final double GRAVITY = 386.1; // in/s^2
    private static final int MAX_REPEATS = 20;
    private static final double SETTLED = 0.05; // in

    private double vx = 0, vy = 0, omega = 0; // in/s field frame and rad/s, smoothed
    private double ax = 0, ay = 0;            // in/s^2, smoothed
    private long lastNanos = 0;
    private boolean started = false;

    private double flightTime = 0, aimOffset = 0, distanceOffset = 0, shotDistance = 0;
    private Pose aimPoint = null;
    private int repeats = 0;
    private boolean settled = false;

    // s, from the ball leaving to it coming down on the hive this many inches away. 0 if the shot can't get that high
    public static double flightTime(double distance) {
        double climb = distance * Math.tan(Math.toRadians(exitAngleDegrees)) - heightToHive;
        return flightTimeScale * Math.sqrt(Math.max(0, 2 * climb / GRAVITY));
    }

    // call every loop before robot.periodic(), which aims the turret and looks up the shooter velocity
    public void update(Pose robot, Velocity velocity, Pose goal, Turret turret, Shooter shooter, long nanos) {
        updateMotion(robot, velocity, nanos);

        // turning moves the turret too, because it isn't in the middle of the robot
        Pose center = PoseMath.offset(robot, Turret.pivotForward, Turret.pivotLeft);
        double turretVx = vx - omega * (center.y() - robot.y());
        double turretVy = vy + omega * (center.x() - robot.x());
        Pose release = new Pose(center.x() + turretVx * aimDelay, center.y() + turretVy * aimDelay);

        // the flight time depends on how far away the aim point is, and the aim point depends on the flight time
        aimPoint = goal;
        settled = false;
        for (repeats = 0; repeats < MAX_REPEATS && !settled; repeats++) {
            flightTime = flightTime(release.distance(aimPoint));
            Pose next = new Pose(goal.x() - turretVx * flightTime, goal.y() - turretVy * flightTime);
            settled = next.distance(aimPoint) < SETTLED;
            aimPoint = next;
        }

        aimOffset = GoalAngleFilter.wrap(directionTo(release, aimPoint) - directionTo(center, goal));
        distanceOffset = release.distance(aimPoint) - center.distance(goal);
        shotDistance = robot.distance(goal) + distanceOffset;

        double offsetRate = turnRate(release, aimPoint, turretVx, turretVy) - turnRate(center, goal, turretVx, turretVy);
        turret.setAimOffset(aimOffset, offsetRate);
        shooter.setDistanceOffset(distanceOffset);
    }

    private void updateMotion(Pose robot, Velocity velocity, long nanos) {
        double newVx = velocity.vx, newVy = velocity.vy;
        if (velocityRobotFrame) {
            double cos = Math.cos(robot.heading()), sin = Math.sin(robot.heading());
            newVx = velocity.vx * cos - velocity.vy * sin;
            newVy = velocity.vx * sin + velocity.vy * cos;
        }
        double dvx = velocitySmoothing * (newVx - vx), dvy = velocitySmoothing * (newVy - vy);
        vx += dvx;
        vy += dvy;
        omega += velocitySmoothing * (velocity.omega - omega);

        double dt = (nanos - lastNanos) / 1e9;
        if (started && dt > 0) {
            ax += velocitySmoothing * (dvx / dt - ax);
            ay += velocitySmoothing * (dvy / dt - ay);
        }
        lastNanos = nanos;
        started = true;
    }

    // aim straight at the goal again
    public void off(Turret turret, Shooter shooter) {
        turret.setAimOffset(0);
        shooter.setDistanceOffset(0);
    }

    // what still has to happen before a ball can be fed, empty = shoot. call after robot.periodic()
    public List<String> waitingFor(Turret turret, Shooter shooter) {
        List<String> waiting = new ArrayList<>();
        if (!turret.isTracking() || turret.isClamped()
                || Math.abs(Turret.ticksToDegrees(turret.getError())) > maxTurretError) waiting.add("turret");
        if (!shooter.isTracking()
                || Math.abs(shooter.getTargetVelocity() - shooter.getVelocity()) > maxFlywheelError) waiting.add("flywheel");
        if (!settled || !Shooter.tableCovers(shotDistance)) waiting.add("distance outside the shooter table");
        if (Math.abs(Math.toDegrees(omega)) > maxTurnRate) waiting.add("turning too fast");
        if (Math.hypot(ax, ay) > maxAcceleration) waiting.add("speeding up or slowing down");
        if (maxSpeed > 0 && getSpeed() > maxSpeed) waiting.add("driving too fast");
        return waiting;
    }

    // deg, field frame
    private static double directionTo(Pose from, Pose to) {
        return Math.toDegrees(Math.atan2(to.y() - from.y(), to.x() - from.x()));
    }

    // deg/s, how fast directionTo() changes while from moves at vx, vy and to stays still
    private static double turnRate(Pose from, Pose to, double vx, double vy) {
        double x = to.x() - from.x(), y = to.y() - from.y();
        return Math.toDegrees((y * vx - x * vy) / Math.max(1, x * x + y * y));
    }

    public double getVx() {
        return vx;
    }

    public double getVy() {
        return vy;
    }

    public double getSpeed() {
        return Math.hypot(vx, vy);
    }

    // s
    public double getFlightTime() {
        return flightTime;
    }

    // times the flight time was calculated on the last update
    public int getRepeats() {
        return repeats;
    }

    // deg
    public double getAimOffset() {
        return aimOffset;
    }

    // in
    public double getDistanceOffset() {
        return distanceOffset;
    }

    // in, the distance the shooter velocity is looked up at
    public double getShotDistance() {
        return shotDistance;
    }

    // null until the first update
    public Pose getAimPoint() {
        return aimPoint;
    }
}
