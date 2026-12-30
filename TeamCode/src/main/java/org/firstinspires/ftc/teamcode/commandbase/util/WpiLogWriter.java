package org.firstinspires.ftc.teamcode.commandbase.util;

import java.io.IOException;
import java.io.OutputStream;
import java.nio.Buffer;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;

// writes a .wpilog file (the format AdvantageScope opens). no FTC or android code in here, RobotLogger is the
// part that knows about the robot.
//
// the opmode thread only copies bytes into memory, a background thread does the slow file writing every
// FLUSH_MS, so a slow disk can't slow the loop. a value is only written when it changes, AdvantageScope holds
// the last one until then.
//
// format: https://github.com/wpilibsuite/allwpilib/blob/main/wpiutil/doc/datalog.adoc
public class WpiLogWriter {
    private static final int FLUSH_MS = 250;           // most data lost if the robot loses power
    private static final int MAX_BUFFER = 4 * 1024 * 1024; // stop buffering past this if the disk is stuck
    private static final int HEADER_BYTES = 17;        // biggest record header
    static long maxBytes = 500_000_000;                // the file ends here, so a forgotten opmode can't fill the hub

    // gets a copy of everything written to the file, on the background thread
    public interface Listener {
        int periodMs(); // how often it wants data. the file is written at least every FLUSH_MS either way

        void onWrite(byte[] bytes, int length); // whole records only. the array is reused, don't keep it
    }

    private static class Entry {
        final int id;
        final String type;
        boolean written = false;
        long a, b, c;        // bits of the last value written (pose uses all 3)
        String text;

        Entry(int id, String type) {
            this.id = id;
            this.type = type;
        }
    }

    private final OutputStream out;
    private final Thread thread;
    private final long startNanos = System.nanoTime();
    private final Map<String, Entry> entries = new HashMap<>();

    // both guarded by this. the background thread swaps them, then writes the full one with no lock held
    private ByteBuffer filling = newBuffer(64 * 1024);
    private ByteBuffer spare = newBuffer(64 * 1024);
    private boolean closed = false;
    private Listener listener = null;

    public WpiLogWriter(OutputStream out) {
        this.out = out;

        filling.put("WPILOG".getBytes(StandardCharsets.UTF_8)).putShort((short) 0x0100).putInt(0);

        // tells AdvantageScope how the bytes of a pose are laid out
        schema("Rotation2d", "double value");
        schema("Translation2d", "double x;double y");
        schema("Pose2d", "Translation2d translation;Rotation2d rotation");

        thread = new Thread(this::writeLoop, "RobotLog");
        thread.setDaemon(true);
        thread.setPriority(Thread.MIN_PRIORITY);
        thread.start();
    }

    // set it right after making the writer, it misses anything already written to the file
    public synchronized void setListener(Listener listener) {
        this.listener = listener;
    }

    public synchronized void number(String name, double value) {
        Entry e = entry(name, "double");
        long bits = Double.doubleToLongBits(value);
        if (e == null || (e.written && e.a == bits)) return;
        e.a = bits;
        e.written = true;
        record(e.id, 8).putDouble(value);
    }

    public synchronized void numbers(String name, double... values) {
        Entry e = entry(name, "double[]");
        if (e == null) return;
        ByteBuffer buf = record(e.id, 8 * values.length);
        for (double v : values) buf.putDouble(v);
    }

    public synchronized void bool(String name, boolean value) {
        Entry e = entry(name, "boolean");
        long bits = value ? 1 : 0;
        if (e == null || (e.written && e.a == bits)) return;
        e.a = bits;
        e.written = true;
        record(e.id, 1).put((byte) bits);
    }

    public synchronized void text(String name, String value) {
        String s = String.valueOf(value);
        Entry e = entry(name, "string");
        if (e == null || (e.written && s.equals(e.text))) return;
        e.text = s;
        e.written = true;
        byte[] bytes = s.getBytes(StandardCharsets.UTF_8);
        record(e.id, bytes.length).put(bytes);
    }

    // meters and radians, what AdvantageScope's field views expect
    public synchronized void pose(String name, double xMeters, double yMeters, double radians) {
        Entry e = entry(name, "struct:Pose2d");
        long a = Double.doubleToLongBits(xMeters);
        long b = Double.doubleToLongBits(yMeters);
        long c = Double.doubleToLongBits(radians);
        if (e == null || (e.written && e.a == a && e.b == b && e.c == c)) return;
        e.a = a;
        e.b = b;
        e.c = c;
        e.written = true;
        record(e.id, 24).putDouble(xMeters).putDouble(yMeters).putDouble(radians);
    }

    // same, but the value can be missing (null), which shows nothing on the field. an array of 0 or 1 poses, because
    // a plain pose stays at its last value
    public synchronized void poseIfAny(String name, double[] metersAndRadians) {
        Entry e = entry(name, "struct:Pose2d[]");
        String text = Arrays.toString(metersAndRadians);
        if (e == null || (e.written && text.equals(e.text))) return;
        e.text = text;
        e.written = true;
        ByteBuffer buf = record(e.id, metersAndRadians == null ? 0 : 24);
        if (metersAndRadians == null) return;
        for (double v : metersAndRadians) buf.putDouble(v);
    }

    // writes everything left and closes the file. safe to call twice
    public void close() {
        synchronized (this) {
            closed = true;
            notifyAll();
        }
        try {
            thread.join(1000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt(); // the thread still finishes the file on its own
        }
    }

    // null = don't write: closed, disk stuck, or this name was already used for a different type
    private Entry entry(String name, String type) {
        if (closed || filling.position() > MAX_BUFFER) return null;

        Entry e = entries.get(name);
        if (e == null) {
            e = new Entry(entries.size() + 1, type);
            entries.put(name, e);

            byte[] n = name.getBytes(StandardCharsets.UTF_8), t = type.getBytes(StandardCharsets.UTF_8);
            ByteBuffer buf = record(0, 1 + 4 + 4 + n.length + 4 + t.length + 4); // entry 0 = control record
            buf.put((byte) 0).putInt(e.id);
            buf.putInt(n.length).put(n);
            buf.putInt(t.length).put(t);
            buf.putInt(0); // no metadata
        }
        return e.type.equals(type) ? e : null;
    }

    private synchronized void schema(String struct, String layout) {
        byte[] bytes = layout.getBytes(StandardCharsets.UTF_8);
        record(entry("/.schema/struct:" + struct, "structschema").id, bytes.length).put(bytes);
    }

    // starts a record and returns the buffer to put its value in. always uses the biggest header sizes:
    // 4 byte id, 4 byte size, 8 byte timestamp
    private ByteBuffer record(int id, int size) {
        int needed = filling.position() + HEADER_BYTES + size;
        if (needed > filling.capacity()) {
            ByteBuffer bigger = newBuffer(Math.max(needed, filling.capacity() * 2));
            ((Buffer) filling).flip(); // the cast keeps this working on the control hub's older android
            bigger.put(filling);
            filling = bigger;
        }
        filling.put((byte) 0x7F).putInt(id).putInt(size).putLong((System.nanoTime() - startNanos) / 1000);
        return filling;
    }

    private static ByteBuffer newBuffer(int size) {
        return ByteBuffer.allocate(size).order(ByteOrder.LITTLE_ENDIAN);
    }

    private void writeLoop() {
        try {
            boolean last = false;
            long written = 0;
            while (!last && written < maxBytes) {
                ByteBuffer full;
                Listener listening;
                synchronized (this) {
                    if (!closed) wait(listener == null ? FLUSH_MS : Math.min(FLUSH_MS, listener.periodMs()));
                    last = closed;
                    full = filling;
                    filling = spare;
                    listening = listener;
                }
                written += full.position();
                out.write(full.array(), 0, full.position());
                out.flush();
                if (listening != null) listening.onWrite(full.array(), full.position());
                ((Buffer) full).clear();
                synchronized (this) {
                    spare = full;
                }
            }
        } catch (IOException | InterruptedException e) {
            // disk full or similar: stop logging, the robot keeps running
        } finally {
            synchronized (this) {
                closed = true;
            }
            try {
                out.close();
            } catch (IOException ignored) {
            }
        }
    }
}
