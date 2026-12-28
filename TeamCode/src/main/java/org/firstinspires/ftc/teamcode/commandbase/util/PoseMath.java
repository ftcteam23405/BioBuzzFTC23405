package org.firstinspires.ftc.teamcode.commandbase.util;

import com.pedropathing.math.Pose;

public final class PoseMath {
    public static final double METERS_PER_INCH = 0.0254;
    private static final double FIELD_CENTER = 70.5; // in, same center teleop resets the pose to

    private PoseMath() {
    }

    // radians -> [-pi, pi]
    public static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    // {x meters, y meters, heading radians} for AdvantageScope. takes a pose the way the rest of the code uses it
    // (inches, blue in red's coordinates) and turns blue's back around, so it's on its real side of the field.
    // AdvantageScope's 2026-2027 field has 0, 0 in the middle, x toward the audience and y toward the blue alliance
    public static double[] onField(Pose pose, Alliance alliance) {
        double x = pose.x(), y = pose.y(), heading = pose.heading();
        if (alliance == Alliance.BLUE) {
            x = 2 * FIELD_CENTER - x;
            y = 2 * FIELD_CENTER - y;
            heading += Math.PI;
        }
        return new double[] {(FIELD_CENTER - y) * METERS_PER_INCH, (x - FIELD_CENTER) * METERS_PER_INCH,
                heading + Math.PI / 2};
    }

    // the other way around: inches and radians measured from the field center -> the way the rest of the code uses it
    public static Pose fromField(double x, double y, double heading, Alliance alliance) {
        Pose red = new Pose(FIELD_CENTER + y, FIELD_CENTER - x, wrap(heading - Math.PI / 2));
        if (alliance == Alliance.RED) return red;
        return new Pose(2 * FIELD_CENTER - red.x(), 2 * FIELD_CENTER - red.y(), wrap(red.heading() + Math.PI));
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
