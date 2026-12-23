package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class ParkLeftPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(9, 134, 0);
    private final Pose parkEnd = poseFactory.of(9, 116, 0);

    /** park — 18 in */
    public Path park() {
        return line(startPose, parkEnd).constant(0);
    }
}
