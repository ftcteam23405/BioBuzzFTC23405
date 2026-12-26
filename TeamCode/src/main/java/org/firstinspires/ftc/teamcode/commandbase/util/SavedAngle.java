package org.firstinspires.ftc.teamcode.commandbase.util;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.IOException;
import java.nio.charset.StandardCharsets;

// one angle (deg) kept in a file on the control hub, so it's still there after the app restarts or the power goes off
public class SavedAngle {
    private static final double MIN_CHANGE = 3;           // deg, smaller moves aren't worth a write
    private static final long MIN_PERIOD = 500_000_000L;  // ns between writes

    private final File file;
    private double saved = Double.NaN;
    private long savedNanos = 0;
    private volatile boolean writing = false;

    public SavedAngle(File file) {
        this.file = file;
    }

    // NaN if nothing was saved yet or the file can't be read
    public double read() {
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            return Double.parseDouble(reader.readLine().trim());
        } catch (IOException | RuntimeException e) {
            return Double.NaN;
        }
    }

    // call every loop. writes on its own thread and only once the angle has changed enough, so it doesn't slow the loop
    public void update(double degrees, long nowNanos) {
        boolean moved = Double.isNaN(saved) || Math.abs(degrees - saved) >= MIN_CHANGE;
        boolean waited = Double.isNaN(saved) || nowNanos - savedNanos >= MIN_PERIOD;
        if (Double.isNaN(degrees) || !moved || !waited || writing) return;

        saved = degrees;
        savedNanos = nowNanos;
        writing = true;
        Thread thread = new Thread(() -> {
            try {
                write(degrees);
            } catch (IOException e) {
                // keep running, startup then uses the last angle that did get saved
            } finally {
                writing = false;
            }
        }, "SavedAngle");
        thread.setDaemon(true);
        thread.start();
    }

    // writes a second file and swaps it in, so losing power halfway leaves the old angle instead of half a number
    void write(double degrees) throws IOException {
        File temp = new File(file.getPath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            out.write(Double.toString(degrees).getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
        if (!temp.renameTo(file)) throw new IOException("couldn't replace " + file);
    }
}
