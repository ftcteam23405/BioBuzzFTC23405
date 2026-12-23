package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class SounderBotsComplementPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(15, 132, -90);
    private final Pose intakeEnd = poseFactory.of(10, 128.5, -90);
    private final Pose park2End = poseFactory.of(10.64, 89.47, -90);

    /** intake — 6.103 in */
    public Path intake() {
        return line(startPose, intakeEnd).linear(startPose, intakeEnd);
    }

    /** park2 — 39.035 in */
    public Path park2() {
        return line(intakeEnd, park2End).linear(intakeEnd, park2End);
    }
}
