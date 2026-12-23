package org.firstinspires.ftc.teamcode.opmodes.autonomous.pathing;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class ParkRightPath {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(8, 80, 90);
    private final Pose parkEnd = poseFactory.of(8, 94, 90);

    /** park — 20 in */
    public Path park() {
        return line(startPose, parkEnd).constant(Math.toRadians(90));
    }
}
