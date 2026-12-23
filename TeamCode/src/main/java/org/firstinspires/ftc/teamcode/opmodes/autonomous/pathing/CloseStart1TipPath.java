package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class CloseStart1TipPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(56.5, 7.5, 0);
    private final Pose parkEnd = poseFactory.of(10, 95, 0);
    private final Pose parkCtrl1 = poseFactory.of(17.07, 36.53, 0);

    /** park — 102.05 in */
    public Path park() {
        return curve(startPose, parkCtrl1, parkEnd).linear(startPose, parkEnd);
    }
}
