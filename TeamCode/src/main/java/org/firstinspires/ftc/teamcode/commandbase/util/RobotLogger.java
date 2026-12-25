package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileOutputStream;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

// one log file per opmode run, on the control hub in /sdcard/FIRST/robotlogs. Robot makes one and logs every
// subsystem in periodic(), so any opmode that uses Robot gets a log with nothing to add.
//
// get them:  adb pull /sdcard/FIRST/robotlogs     then open the .wpilog in AdvantageScope
// log more:  robot.log.number("Shooter/MyValue", x)     the part before the / is the folder it shows up in
//
// if anything goes wrong making the file, logging turns itself off and the opmode runs like normal
@Configurable
@Config
public class RobotLogger implements OpModeManagerNotifier.Notifications {
    public static boolean enabled = true;
    public static int maxLogs = 100; // the oldest logs past this are deleted when a new one starts

    private static final String TAG = "RobotLogger";
    private static final File FOLDER = new File(AppUtil.FIRST_FOLDER, "robotlogs");
    private static final double METERS_PER_INCH = 0.0254;
    private static final double FIELD_CENTER = 70.5; // in, same center teleop resets the pose to

    private final Alliance alliance;
    private WpiLogWriter writer = null; // null = not logging

    public RobotLogger(Alliance alliance) {
        this.alliance = alliance;
        if (!enabled) return;

        try {
            OpModeManagerImpl manager =
                    OpModeManagerImpl.getOpModeManagerOfActivity(AppUtil.getInstance().getActivity());
            OpMode opMode = manager.registerListener(this); // tells us about start and stop
            String name = manager.getActiveOpModeName();

            FOLDER.mkdirs();
            deleteOldLogs();
            String time = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(new Date());
            File file = new File(FOLDER, time + "_" + name.replaceAll("[^A-Za-z0-9]+", "") + ".wpilog");
            writer = new WpiLogWriter(new FileOutputStream(file));
            writer.setListener(new LiveView()); // off until it's turned on in panels

            text("Info/OpMode", name);
            text("Info/Alliance", alliance.toString());
            // AdvantageScope looks for these two names to color auto and teleop on the timeline
            bool("DS:enabled", false);
            bool("DS:autonomous", opMode != null && opMode.getClass().isAnnotationPresent(Autonomous.class));
        } catch (Exception e) {
            RobotLog.ee(TAG, e, "couldn't start the log, running without it");
        }
    }

    public void number(String name, double value) {
        if (writer != null) writer.number(name, value);
    }

    public void bool(String name, boolean value) {
        if (writer != null) writer.bool(name, value);
    }

    public void text(String name, String value) {
        if (writer != null) writer.text(name, value);
    }

    // for AdvantageScope's field views. takes a pose the way the rest of the code uses it (inches, blue in red's
    // coordinates) and turns blue's back around, so the robot shows up on its real side of the field
    public void pose(String name, Pose pose) {
        if (writer == null) return;
        double[] p = onField(pose);
        writer.pose(name, p[0], p[1], p[2]);
    }

    // same, but null shows nothing on the field instead of leaving the robot at its last spot
    public void poseIfAny(String name, Pose pose) {
        if (writer != null) writer.poseIfAny(name, pose == null ? null : onField(pose));
    }

    // {x meters, y meters, heading radians}
    private double[] onField(Pose pose) {
        double x = pose.x(), y = pose.y(), heading = pose.heading();
        if (alliance == Alliance.BLUE) {
            x = 2 * FIELD_CENTER - x;
            y = 2 * FIELD_CENTER - y;
            heading += Math.PI;
        }
        return new double[] {x * METERS_PER_INCH, y * METERS_PER_INCH, heading};
    }

    private static void deleteOldLogs() {
        File[] logs = FOLDER.listFiles((dir, name) -> name.endsWith(".wpilog"));
        if (logs == null) return;
        Arrays.sort(logs); // names start with the date, so this is oldest first
        for (int i = 0; i <= logs.length - Math.max(1, maxLogs); i++) {
            logs[i].delete();
        }
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
        bool("DS:enabled", true);
    }

    // runs after the opmode's own stop(), even if it crashed
    @Override
    public void onOpModePostStop(OpMode opMode) {
        if (writer == null) return;
        bool("DS:enabled", false);
        writer.close(); // anything logged after this is ignored
    }
}
