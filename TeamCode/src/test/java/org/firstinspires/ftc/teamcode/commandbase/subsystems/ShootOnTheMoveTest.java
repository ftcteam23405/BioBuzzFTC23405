package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.commandbase.util.ShootOnTheMove;
import org.junit.Test;

import java.util.List;
import java.util.stream.Collectors;

// drives past the goal in SimulatedDrive and checks where the balls land
public class ShootOnTheMoveTest {
    private static final double STRAFE_SPEED = 30; // in/s

    // starts standing still at the goal + dx, dy, then drives like this for 2.6 s
    private static SimulatedDrive drive(boolean compensate, double dx, double dy, double vx, double vy, double turn) {
        SimulatedDrive drive = new SimulatedDrive(SimulatedDrive.GOAL.x() + dx, SimulatedDrive.GOAL.y() + dy, 0);
        drive.compensate = compensate;
        drive.drive(0, 0, 0, 100, 2); // spin up
        drive.shots.clear();
        drive.drive(vx, vy, turn, 100, 2.6);
        return drive;
    }

    private static List<SimulatedDrive.Shot> ready(SimulatedDrive drive) {
        return drive.shots.stream().filter(shot -> shot.ready).collect(Collectors.toList());
    }

    private static double averageMiss(List<SimulatedDrive.Shot> shots) {
        return shots.stream().mapToDouble(SimulatedDrive.Shot::miss).average().orElse(Double.NaN);
    }

    private static void assertHits(double inches, int atLeast, SimulatedDrive drive) {
        List<SimulatedDrive.Shot> ready = ready(drive);
        assertTrue("only shot " + ready.size(), ready.size() >= atLeast);
        for (SimulatedDrive.Shot shot : ready) assertTrue("missed by " + shot.miss(), shot.miss() < inches);
    }

    @Test
    public void standingStillAimsAtTheGoal() {
        assertHits(1, 9, drive(true, -67, 0, 0, 0, 0));
    }

    @Test
    public void strafingPastTheGoalHits() {
        assertHits(4, 7, drive(true, -67, -60, 0, STRAFE_SPEED, 0));
        // the same drive aimed straight at the goal carries the balls along with the robot
        assertTrue(averageMiss(drive(false, -67, -60, 0, STRAFE_SPEED, 0).shots) > 15);
    }

    @Test
    public void drivingAtAndAwayFromTheGoalHits() {
        assertHits(4, 5, drive(true, -95, 0, 14, 0, 0));
        assertHits(4, 4, drive(true, -40, 0, -14, 0, 0));
    }

    @Test
    public void strafingAndTurningHits() {
        assertHits(6, 3, drive(true, -67, -60, 0, STRAFE_SPEED, 90));
        assertHits(6, 5, drive(true, -67, -60, 0, STRAFE_SPEED, -90));
    }

    @Test
    public void doesNotShootWhenItWouldMiss() {
        for (SimulatedDrive.Shot shot : drive(true, -67, -60, 0, STRAFE_SPEED, 200).shots)
            if (shot.time > 3) assertTrue(shot.waitingFor, shot.waitingFor.contains("turning too fast"));

        // driving away needs a shot much longer than the table goes
        for (SimulatedDrive.Shot shot : drive(true, -67, 0, -50, 0, 0).shots)
            if (shot.time > 3) assertTrue(shot.waitingFor, shot.waitingFor.contains("shooter table"));

        // every shot fed while it speeds up, which takes 0.3 s
        List<SimulatedDrive.Shot> speedingUp = drive(true, -67, -60, 0, STRAFE_SPEED, 0).shots;
        assertTrue(speedingUp.get(0).waitingFor.contains("speeding up"));
    }

    // from anywhere it's willing to shoot at full speed, a ball flying for the calculated time comes down on the goal
    @Test
    public void flightTimeMatchesTheAimPointAtFullSpeed() {
        SimulatedDrive drive = drive(true, -67, 0, 0, 0, 0);
        int checked = 0;
        for (double distance = 30; distance <= 120; distance += 10) {
            Pose robot = new Pose(SimulatedDrive.GOAL.x() - distance, SimulatedDrive.GOAL.y(), 0);
            for (double direction = 0; direction < 360; direction += 15) {
                double vx = 79 * Math.cos(Math.toRadians(direction)), vy = 79 * Math.sin(Math.toRadians(direction));
                ShootOnTheMove moving = new ShootOnTheMove();
                for (int i = 0; i < 50; i++) moving.update(robot, new Velocity(vx, vy, 0), SimulatedDrive.GOAL,
                        drive.turret, drive.shooter, i * 20_000_000L);
                if (moving.waitingFor(drive.turret, drive.shooter).contains("distance outside the shooter table")) continue;
                checked++;

                Pose aimPoint = moving.getAimPoint();
                Pose release = new Pose(robot.x() + Turret.pivotForward + vx * ShootOnTheMove.aimDelay,
                        robot.y() + vy * ShootOnTheMove.aimDelay);
                double airTime = ShootOnTheMove.flightTime(release.distance(aimPoint),
                        Shooter.autoHood ? Shooter.hoodFor(moving.getShotDistance()) : drive.shooter.getHoodPos());
                assertEquals(SimulatedDrive.GOAL.x(), aimPoint.x() + vx * airTime, 0.1);
                assertEquals(SimulatedDrive.GOAL.y(), aimPoint.y() + vy * airTime, 0.1);
            }
        }
        assertTrue("only checked " + checked, checked > 10);
    }
}
