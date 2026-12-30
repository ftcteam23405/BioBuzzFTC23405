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
import org.firstinspires.ftc.teamcode.BuildConfig;

import java.io.File;
import java.io.FileOutputStream;
import java.lang.reflect.Field;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

// one log file per opmode run, on the control hub in /sdcard/FIRST/robotlogs. Robot makes one and logs every
// subsystem in periodic(), so any opmode that uses Robot gets a log with nothing to add.
//
// get them:  tools/robotlogs copies them to the computer and GitHub by itself, then open them in AdvantageScope
// named:     2026-12-24_15-42-07_Teleop_RED_Match12.wpilog (the match part only if the driver station has a number)
// log more:  robot.log.number("Shooter/MyValue", x)     the part before the / is the folder it shows up in
//
// if anything goes wrong making the file, logging turns itself off and the opmode runs like normal
@Configurable
@Config
public class RobotLogger implements OpModeManagerNotifier.Notifications, PoseTracker.Log {
    public static boolean enabled = true;
    // the oldest logs past either of these are deleted when a new one starts, even if they were never copied
    public static int maxLogs = 100;
    public static int maxTotalMb = 2000;

    private static final String TAG = "RobotLogger";
    private static final File FOLDER = new File(AppUtil.FIRST_FOLDER, "robotlogs");

    private final Alliance alliance;
    private WpiLogWriter writer = null; // null = not logging
    private volatile boolean started = false;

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
            Date now = new Date();
            int match = matchNumber();
            String time = new SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(now);
            File file = new File(FOLDER, time + "_" + name.replaceAll("[^A-Za-z0-9]+", "") + "_" + alliance
                    + (match > 0 ? "_Match" + match : "") + ".wpilog");
            writer = new WpiLogWriter(new FileOutputStream(file));
            writer.setListener(new LiveView()); // off until it's turned on in panels

            text("Info/OpMode", name);
            text("Info/Alliance", alliance.toString());
            text("Info/Started", new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ssZ", Locale.US).format(now));
            text("Info/Code", BuildConfig.CODE_VERSION); // branch and commit, see TeamCode/build.gradle
            if (match > 0) number("Info/Match", match);
            // AdvantageScope looks for these two names to color auto and teleop on the timeline
            bool("DS:enabled", false);
            bool("DS:autonomous", opMode != null && opMode.getClass().isAnnotationPresent(Autonomous.class));
            if (started || alreadyStarted(opMode)) bool("DS:enabled", true);
        } catch (Exception e) {
            RobotLog.ee(TAG, e, "couldn't start the log, running without it");
        }
    }

    // init() runs on its own thread, so start can be pressed before Robot exists, and then onOpModePreStart() was
    // called too early to reach us. the sdk has no getter for this
    private static boolean alreadyStarted(OpMode opMode) {
        try {
            Field field = OpMode.class.getSuperclass().getDeclaredField("isStarted");
            field.setAccessible(true);
            return field.getBoolean(opMode);
        } catch (Exception e) {
            return false;
        }
    }

    public void number(String name, double value) {
        if (writer != null) writer.number(name, value);
    }

    // a list of numbers, written every time even if it's the same
    public void numbers(String name, double... values) {
        if (writer != null) writer.numbers(name, values);
    }

    public void bool(String name, boolean value) {
        if (writer != null) writer.bool(name, value);
    }

    public void text(String name, String value) {
        if (writer != null) writer.text(name, value);
    }

    // for AdvantageScope's field views. takes a pose the way the rest of the code uses it (inches, blue in red's
    // coordinates) and turns blue's back around, so the robot shows up on its real side of the field
    // FTC fields there have (0, 0) in the center, +x toward the audience and +y toward blue
    public void pose(String name, Pose pose) {
        if (writer == null) return;
        double[] p = PoseMath.onField(pose, alliance);
        writer.pose(name, p[0], p[1], p[2]);
    }

    // same, but null shows nothing on the field instead of leaving the robot at its last spot
    public void poseIfAny(String name, Pose pose) {
        if (writer != null) writer.poseIfAny(name, pose == null ? null : PoseMath.onField(pose, alliance));
    }

    // the match number picked on the driver station, 0 if there isn't one. the sdk has no getter for it
    private static int matchNumber() {
        try {
            Field field = OpModeManagerImpl.class.getDeclaredField("matchNumber");
            field.setAccessible(true);
            return field.getInt(null);
        } catch (Exception e) {
            return 0;
        }
    }

    private static void deleteOldLogs() {
        File[] logs = FOLDER.listFiles((dir, name) -> name.endsWith(".wpilog"));
        if (logs == null) return;
        Arrays.sort(logs); // names start with the date, so this is oldest first
        int count = 0;
        long bytes = 0;
        for (int i = logs.length - 1; i >= 0; i--) {
            count++;
            bytes += logs[i].length();
            if (count >= Math.max(1, maxLogs) || bytes > maxTotalMb * 1_000_000L) logs[i].delete();
        }
    }

    @Override
    public void onOpModePreInit(OpMode opMode) {
    }

    @Override
    public void onOpModePreStart(OpMode opMode) {
        started = true;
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
