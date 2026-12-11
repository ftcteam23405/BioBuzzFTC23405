package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class CloseStart2TipPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(56.5, 7.5, 180);
    private final Pose intakeEnd = poseFactory.of(11, 7.5, 180);
    private final Pose goAcross1End = poseFactory.of(63.4, 25.59, 90);
    private final Pose goAcross2End = poseFactory.of(63, 116, 90);
    private final Pose goToFlowerEnd = poseFactory.of(47, 121.91, 90);
    private final Pose backUpFlowerEnd = poseFactory.of(47.05, 112.9, 90);
    private final Pose park1End = poseFactory.of(10, 63, 0);
    private final Pose newMoveEnd = poseFactory.of(10, 95, 0);

    /** intake — 45.5 in */
    public Path intake() {
        return line(startPose, intakeEnd).linear(startPose, intakeEnd);
    }

    /** goAcross1 — 55.435 in */
    public Path goAcross1() {
        return line(intakeEnd, goAcross1End).linear(intakeEnd, goAcross1End);
    }

    /** goAcross2 — 90.411 in */
    public Path goAcross2() {
        return line(goAcross1End, goAcross2End).constant(Math.toRadians(90));
    }

    /** goToFlower — 17.057 in */
    public Path goToFlower() {
        return line(goAcross2End, goToFlowerEnd).linear(goAcross2End, goToFlowerEnd);
    }

    /** backUpFlower — 9.01 in */
    public Path backUpFlower() {
        return line(goToFlowerEnd, backUpFlowerEnd).constant(Math.toRadians(90));
    }

    /** goToFlower2 — 9.01 in */
    public Path goToFlower2() {
        return line(backUpFlowerEnd, goToFlowerEnd).constant(Math.toRadians(90));
    }

    /** park1 — 69.566 in */
    public Path park1() {
        return line(goToFlowerEnd, park1End).linear(goToFlowerEnd, park1End);
    }

    /** New move — 32 in */
    public Path newMove() {
        return line(park1End, newMoveEnd).linear(park1End, newMoveEnd);
    }
}
