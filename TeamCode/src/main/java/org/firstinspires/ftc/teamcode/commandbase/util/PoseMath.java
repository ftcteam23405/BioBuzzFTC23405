package org.firstinspires.ftc.teamcode.commandbase.util;

import com.pedropathing.math.Pose;

public final class PoseMath {
    private PoseMath() {
    }

    // radians -> [-pi, pi]
    public static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    // the point forward / left inches from a pose, same heading
    public static Pose offset(Pose pose, double forward, double left) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        return new Pose(
                pose.x() + forward * cos - left * sin,
                pose.y() + forward * sin + left * cos,
                pose.heading());
    }

    // drives pose the way the robot went from -> to, as the robot saw it (forward, left, turn). this is how
    // odometry's motion gets used without its drift: from and to can both be off by the same amount
    public static Pose moveLike(Pose pose, Pose from, Pose to) {
        double dx = to.x() - from.x(), dy = to.y() - from.y();
        double cos = Math.cos(from.heading()), sin = Math.sin(from.heading());
        Pose moved = offset(pose, dx * cos + dy * sin, -dx * sin + dy * cos);
        return moved.withHeading(wrap(pose.heading() + to.heading() - from.heading()));
    }
}
