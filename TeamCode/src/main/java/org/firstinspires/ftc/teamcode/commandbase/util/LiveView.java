package org.firstinspires.ftc.teamcode.commandbase.util;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.RobotLog;

import java.nio.Buffer;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.HashMap;
import java.util.Map;

// sends everything RobotLogger logs to AdvantageScope live, through ftc dashboard.
//
// PRACTICE ONLY, ftc dashboard isn't allowed over wifi at competitions (R704). it's off until you turn it on, and
// off again whenever the robot app restarts, so always leave these defaults alone
//
// use it:  1. computer on the control hub's wifi
//          2. AdvantageScope settings: live source = FTC Dashboard, robot address = 192.168.43.1
//          3. File > Connect to Robot
//          4. panels: LiveView > enabled = true, any time, also while an opmode is running
//
// poses get " Pose" added to their name (Drive/Pose is "Drive/Pose Pose"), drag those onto the 2D field.
// a number that's NaN isn't sent, so live it stays at its last value (the log file does have the NaN)
//
// it reads the bytes going into the log file, on the logger's background thread, so the opmode's loop does no extra
// work and anything new that gets logged shows up here too. it needs RobotLogger.enabled
@Configurable
@Config
public class LiveView implements WpiLogWriter.Listener {
    public static boolean enabled = false;
    public static int updatesPerSecond = 20;

    private static final String TAG = "LiveView";
    private static final double INCHES_PER_METER = 1 / 0.0254;

    private static class Value {
        final String name, type;
        boolean set = false;
        double x, y, heading; // a number or boolean is in x. a pose is in inches and radians
        String text;

        Value(String name, String type) {
            this.name = name;
            this.type = type;
        }
    }

    // the last value of everything, kept while off too: the log only has changes, so a value that was set
    // before turning this on wouldn't show up otherwise
    private final Map<Integer, Value> values = new HashMap<>();
    private boolean broken = false;

    @Override
    public int periodMs() {
        return enabled ? 1000 / Math.max(1, Math.min(50, updatesPerSecond)) : Integer.MAX_VALUE;
    }

    @Override
    public void onWrite(byte[] bytes, int length) {
        if (broken) return;
        try {
            read(ByteBuffer.wrap(bytes, 0, length).order(ByteOrder.LITTLE_ENDIAN));
            if (enabled) send();
        } catch (Exception e) {
            broken = true; // never take the log file down with it
            RobotLog.ee(TAG, e, "live view stopped, the log file is still being written");
        }
    }

    // only knows the layout WpiLogWriter.record() makes, not every .wpilog
    private void read(ByteBuffer buf) {
        if (buf.hasRemaining() && buf.get(0) == 'W') skip(buf, 12); // the file starts with "WPILOG", records with 0x7F
        while (buf.hasRemaining()) {
            buf.get(); // header sizes, always the same
            int id = buf.getInt(), size = buf.getInt();
            buf.getLong(); // timestamp
            int end = buf.position() + size;
            if (id == 0) {
                buf.get(); // always a "start" record, it says what an id means
                values.put(buf.getInt(), new Value(text(buf, buf.getInt()), text(buf, buf.getInt())));
            } else {
                read(buf, size, values.get(id));
            }
            ((Buffer) buf).position(end); // the cast keeps this working on the control hub's older android
        }
    }

    private void read(ByteBuffer buf, int size, Value v) {
        if (v == null) return;
        v.set = true;
        switch (v.type) {
            case "double":
                v.x = buf.getDouble();
                break;
            case "boolean":
                v.x = buf.get();
                break;
            case "string":
                v.text = text(buf, size);
                break;
            case "struct:Pose2d":
            case "struct:Pose2d[]": // only the first one
                boolean any = size >= 24;
                v.x = any ? buf.getDouble() * INCHES_PER_METER : Double.NaN; // NaN = not drawn on the field
                v.y = any ? buf.getDouble() * INCHES_PER_METER : Double.NaN;
                v.heading = any ? buf.getDouble() : Double.NaN;
                break;
        }
    }

    private void send() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard == null || !dashboard.isEnabled()) return;

        TelemetryPacket packet = new TelemetryPacket(false);
        for (Value v : values.values()) {
            // AdvantageScope works out enabled by itself when live, and these would get in its way
            if (!v.set || v.name.startsWith("DS:")) continue;
            switch (v.type) {
                case "double":
                    // everything is sent as text, and a "NaN" would turn the whole field into text
                    if (!Double.isNaN(v.x) && !Double.isInfinite(v.x)) packet.put(v.name, v.x);
                    break;
                case "boolean":
                    packet.put(v.name, v.x != 0);
                    break;
                case "string":
                    packet.put(v.name, v.text);
                    break;
                case "struct:Pose2d":
                case "struct:Pose2d[]":
                    // AdvantageScope puts these three back together into one pose
                    packet.put(v.name + " x", v.x);
                    packet.put(v.name + " y", v.y);
                    packet.put(v.name + " heading", v.heading);
                    break;
            }
        }
        dashboard.sendTelemetryPacket(packet);
    }

    private static String text(ByteBuffer buf, int size) {
        String s = new String(buf.array(), buf.position(), size, StandardCharsets.UTF_8);
        skip(buf, size);
        return s;
    }

    private static void skip(ByteBuffer buf, int size) {
        ((Buffer) buf).position(buf.position() + size);
    }
}
