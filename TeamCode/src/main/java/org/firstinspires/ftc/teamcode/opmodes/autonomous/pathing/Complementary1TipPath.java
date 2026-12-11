package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class Complementary1TipPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(31, 132, 90);
    private final Pose leaveEnd = poseFactory.of(48, 108, 90);
    private final Pose intakeFromFlowerEnd = poseFactory.of(48, 118, 90);
    private final Pose backUpFlowerEnd = poseFactory.of(48, 109, 90);
    private final Pose parkEnd = poseFactory.of(11, 118, 0);
    private final Pose parkCtrl1 = poseFactory.of(34, 98, 0);

    /** leave — 29.411 in */
    public Path leave() {
        return line(startPose, leaveEnd).constant(Math.toRadians(90));
    }

    /** intakeFromFlower — 10 in */
    public Path intakeFromFlower() {
        return line(leaveEnd, intakeFromFlowerEnd).tangent();
    }

    /** backUpFlower — 9 in, back off the flower to shake the pollen loose */
    public Path backUpFlower() {
        return line(intakeFromFlowerEnd, backUpFlowerEnd).constant(Math.toRadians(90));
    }

    /** intakeFromFlower2 — 9 in, hit the flower again */
    public Path intakeFromFlower2() {
        return line(backUpFlowerEnd, intakeFromFlowerEnd).constant(Math.toRadians(90));
    }

    /** park — 43.395 in */
    public Path park() {
        return curve(intakeFromFlowerEnd, parkCtrl1, parkEnd).linear(intakeFromFlowerEnd, parkEnd);
    }
}
