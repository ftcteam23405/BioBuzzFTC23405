package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class ComplementaryShootPreloadParkPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(31, 132, -90);
    private final Pose parkEnd = poseFactory.of(9.77, 116.36, 0);

    /** park — 26.369 in */
    public Path park() {
        return line(startPose, parkEnd).linear(startPose, parkEnd);
    }
}
