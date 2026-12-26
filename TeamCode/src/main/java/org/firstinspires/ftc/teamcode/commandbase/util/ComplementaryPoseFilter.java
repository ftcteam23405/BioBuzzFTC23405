package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

// GoalAngleFilter's idea for the whole robot pose:
//   1. predict: move the estimate by however far odometry says the robot just drove
//   2. correct: on a new limelight frame, move the estimate part of the way to it
// the weights are starting guesses, tune them from the logs
@Configurable
@Config
public class ComplementaryPoseFilter implements PoseFilter {
    // 0..1 share of each new limelight frame. 0 = odometry only, 1 = limelight only
    public static double positionWeight = 0.1;
    public static double headingWeight = 0.05;
    // limelight poses further than this from the estimate are ignored...
    public static double maxJumpInches = 12;
    public static double maxJumpDegrees = 20;
    public static int maxRejects = 10; // ...until this many in a row disagree, then it snaps to the limelight

    private final double[] weights; // {position, heading}, null = the settings above

    public ComplementaryPoseFilter() {
        weights = null;
    }

    // fixed weights, for comparing a few of them in PoseReplay
    public ComplementaryPoseFilter(double positionWeight, double headingWeight) {
        weights = new double[] {positionWeight, headingWeight};
    }

    private Pose estimate = null;
    private Pose lastOdometry = null;
    private int rejects = 0;

    @Override
    public Pose update(Pose odometry, Pose limelight) {
        estimate = estimate == null ? odometry : PoseMath.moveLike(estimate, lastOdometry, odometry);
        lastOdometry = odometry;
        if (limelight != null) correct(limelight);
        return estimate;
    }

    private void correct(Pose limelight) {
        double dx = limelight.x() - estimate.x(), dy = limelight.y() - estimate.y();
        double dHeading = PoseMath.wrap(limelight.heading() - estimate.heading());

        if (Math.hypot(dx, dy) > maxJumpInches || Math.abs(Math.toDegrees(dHeading)) > maxJumpDegrees) {
            rejects++;
            if (rejects >= maxRejects) {
                estimate = limelight;
                rejects = 0;
            }
            return;
        }

        rejects = 0;
        double position = weights == null ? positionWeight : weights[0];
        double heading = weights == null ? headingWeight : weights[1];
        estimate = new Pose(
                estimate.x() + position * dx,
                estimate.y() + position * dy,
                PoseMath.wrap(estimate.heading() + heading * dHeading));
    }

    @Override
    public void reset() {
        estimate = null;
        lastOdometry = null;
        rejects = 0;
    }
}
