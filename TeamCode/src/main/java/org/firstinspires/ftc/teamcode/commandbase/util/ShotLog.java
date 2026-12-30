package org.firstinspires.ftc.teamcode.commandbase.util;

import android.content.Context;

import com.qualcomm.robotcore.util.RobotLog;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Arrays;

import fi.iki.elonen.NanoHTTPD;

// shooter log for tools/shotlab (phone slow-mo + this = how consistent the shooter is).
// add() only fills an array, so it costs nothing in the loop. save() writes the file on its own thread after
// the opmode stops, and the robot's web server hands it out at http://192.168.43.1:8080/shotlog
public class ShotLog {
    private static final String HEADER = "t,target,velocity,power,battery,hood,distance,shooting,turret_deg,"
            + "laser,position,current,control_hub_volts,expansion_hub_volts,kP,kS,kV";
    private static final int COLUMNS = 17;
    private static final int MAX_ROWS = 60000; // ~10 min at 100 hz, new rows are dropped after that

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "shotlog.csv");
    private static final Object FILE_LOCK = new Object();

    private double[] data = new double[2000 * COLUMNS];
    private int rows = 0;
    private long startNanos = System.nanoTime();
    private long startWallMs = System.currentTimeMillis();

    // call from the opmode's start()
    public void start() {
        rows = 0;
        startNanos = System.nanoTime();
        startWallMs = System.currentTimeMillis();
    }

    // call once per loop, right after the shooter was updated. turret is in deg, position (the flywheel's
    // encoder) in motor ticks. use NaN for anything that wasn't read. readNanos is System.nanoTime() when the encoders were read
    public void add(long readNanos, double target, double velocity, double power, double battery, double hood,
                    double distance, boolean shooting, double turret, boolean laser, double position, double current,
                    double controlHubVolts, double expansionHubVolts) {
        if (rows >= MAX_ROWS) return;
        if ((rows + 1) * COLUMNS > data.length) data = Arrays.copyOf(data, data.length * 2);

        int i = rows * COLUMNS;
        data[i] = (readNanos - startNanos) / 1e9;
        data[i + 1] = target;
        data[i + 2] = velocity;
        data[i + 3] = power;
        data[i + 4] = battery;
        data[i + 5] = hood;
        data[i + 6] = distance;
        data[i + 7] = shooting ? 1 : 0;
        data[i + 8] = turret;
        data[i + 9] = laser ? 1 : 0;
        data[i + 10] = position;
        data[i + 11] = current;
        data[i + 12] = controlHubVolts;
        data[i + 13] = expansionHubVolts;
        // every row, because they can be changed in panels while it runs
        data[i + 14] = Shooter.kP;
        data[i + 15] = Shooter.kS;
        data[i + 16] = Shooter.kV;
        rows++;
    }

    // call from stop(). keeps the last file if the shooter never ran, so an accidental start doesn't erase it
    public void save() {
        if (rows == 0) return;

        final double[] saved = data;
        final int count = rows;
        final long wallMs = startWallMs;
        data = new double[2000 * COLUMNS]; // the writer thread owns the old array now
        rows = 0;

        new Thread(() -> write(saved, count, wallMs), "ShotLog").start();
    }

    private static void write(double[] data, int rows, long wallMs) {
        synchronized (FILE_LOCK) {
            try (BufferedWriter out = new BufferedWriter(new FileWriter(FILE))) {
                out.write("# start_ms=" + wallMs + "\n" + HEADER + "\n");
                StringBuilder line = new StringBuilder();
                for (int r = 0; r < rows; r++) {
                    line.setLength(0);
                    for (int c = 0; c < COLUMNS; c++) {
                        if (c > 0) line.append(',');
                        double v = data[r * COLUMNS + c];
                        // 4 decimals, 7 for the gains because they're so small. String.format is way too slow for
                        // this many numbers
                        double places = c < 14 ? 1e4 : 1e7;
                        if (Double.isNaN(v)) line.append("nan");
                        else line.append(Math.round(v * places) / places);
                    }
                    out.write(line.append('\n').toString());
                }
            } catch (IOException e) {
                RobotLog.ee("ShotLog", e, "couldn't save the shot log");
            }
        }
    }

    // the sdk finds this by the annotation and calls it when the robot controller app starts
    @WebHandlerRegistrar
    public static void registerWebHandler(Context context, WebHandlerManager manager) {
        manager.register("/shotlog", session -> {
            StringBuilder text = new StringBuilder();
            // the hub's clock is often wrong, sending it lets the computer work out by how much
            text.append("# hub_now_ms=").append(System.currentTimeMillis()).append('\n');
            synchronized (FILE_LOCK) {
                if (!FILE.exists())
                    return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.NOT_FOUND,
                            NanoHTTPD.MIME_PLAINTEXT, "no shot log saved yet");
                try (BufferedReader in = new BufferedReader(new FileReader(FILE))) {
                    String line;
                    while ((line = in.readLine()) != null) text.append(line).append('\n');
                }
            }
            return NanoHTTPD.newFixedLengthResponse(NanoHTTPD.Response.Status.OK, "text/csv", text.toString());
        });
    }
}
