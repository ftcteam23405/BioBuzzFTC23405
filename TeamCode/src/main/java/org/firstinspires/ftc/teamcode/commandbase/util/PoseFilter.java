package org.firstinspires.ftc.teamcode.commandbase.util;

import com.pedropathing.math.Pose;

// anything that turns odometry + limelight poses into one robot pose. to try a different filter, implement this
// and hand it to PoseTracker (see Robot). to try it on a drive you already
// recorded, add it to the list in PoseReplay (TeamCode/src/test)
public interface PoseFilter {
    // call every loop. odometry = pedro's pose now. limelight = where the tags say the robot is NOW (already moved
    // forward to make up for the camera's latency), null on loops without a new frame
    Pose update(Pose odometry, Pose limelight);

    // call when the odometry is moved by hand (setPose, heading reset), or the jump gets read as driving
    void reset();
}
