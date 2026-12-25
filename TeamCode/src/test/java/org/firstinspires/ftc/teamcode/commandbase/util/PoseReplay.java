package org.firstinspires.ftc.teamcode.commandbase.util;

import org.junit.Assume;
import org.junit.Test;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.nio.Buffer;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

import com.pedropathing.math.Pose;

// runs a recorded drive through other pose filters, on your computer, no robot needed.
//
// 1. put a robot log (.wpilog) in TeamCode/replay
// 2. add the filters you want to try to filters() below
// 3. click the green arrow next to replay()
// 4. open the ..._replayed.wpilog it makes next to your log in AdvantageScope. it's the same log plus Replayed/<filter>
//    poses, drag them onto the 2D field. if the log has "I'm here" points, each filter's error is printed too
//
// uses the PoseTracker settings from the code, not whatever they were on the robot (fieldCenterToTagsInches and so
// on), so you can try different ones of those as well
public class PoseReplay {
    private static final File FOLDER = new File("replay"); // tests run in TeamCode/

    private static Map<String, PoseFilter> filters() {
        Map<String, PoseFilter> filters = new LinkedHashMap<>();
        filters.put("Current", new ComplementaryPoseFilter());
        filters.put("LimelightWeight0.3", new ComplementaryPoseFilter(0.3, 0.15));
        filters.put("LimelightWeight0.03", new ComplementaryPoseFilter(0.03, 0.015));
        return filters;
    }

    @Test
    public void replay() throws IOException {
        FOLDER.mkdirs();
        File[] logs = FOLDER.listFiles((dir, name) -> name.endsWith(".wpilog") && !name.endsWith("_replayed.wpilog"));
        Assume.assumeTrue("no logs, put a .wpilog in " + FOLDER.getAbsolutePath(), logs != null && logs.length > 0);
        for (File log : logs) {
            Result result = run(Files.readAllBytes(log.toPath()), filters());
            File out = new File(FOLDER, log.getName().replace(".wpilog", "_replayed.wpilog"));
            Files.write(out.toPath(), result.log);
            System.out.println("\n" + log.getName() + ": " + result.loops + " loops\n" + result.table());
            System.out.println("open in AdvantageScope: " + out.getAbsolutePath());
        }
    }

    static class Result {
        byte[] log;
        int loops = 0;
        final Map<String, List<Double>> inches = new LinkedHashMap<>(); // error at each "I'm here", per source
        final Map<String, Pose> last = new LinkedHashMap<>();           // where each filter ended up

        String table() {
            StringBuilder s = new StringBuilder();
            boolean any = false;
            for (Map.Entry<String, List<Double>> e : inches.entrySet()) {
                double total = 0, worst = 0;
                for (double d : e.getValue()) {
                    total += d;
                    worst = Math.max(worst, d);
                }
                if (e.getValue().isEmpty()) continue;
                any = true;
                s.append(String.format(Locale.US, "  %-20s average %.2f in, worst %.2f in, %d points%n",
                        e.getKey(), total / e.getValue().size(), worst, e.getValue().size()));
            }
            return any ? s.toString() : "  no \"I'm here\" points in this log, so no errors to show\n";
        }
    }

    // error sums over one "I'm here"
    private static class Error {
        double x, y;
        int n;
    }

    static Result run(byte[] log, Map<String, PoseFilter> filters) {
        Result result = new Result();
        ByteBuffer in = ByteBuffer.wrap(log).order(ByteOrder.LITTLE_ENDIAN);
        if (in.getInt(0) != 0x4C495057) throw new IllegalArgumentException("not a .wpilog"); // "WPIL"
        ((Buffer) in).position(12 + in.getInt(8));

        ByteArrayOutputStream out = new ByteArrayOutputStream(log.length * 2);
        out.write(log, 0, in.position());

        Map<Integer, String> names = new HashMap<>();
        Map<String, PoseTracker> trackers = new LinkedHashMap<>();
        Map<String, Error> errors = new LinkedHashMap<>();
        Alliance alliance = Alliance.RED;
        double[] frame = null, knownPoint = null;
        boolean measuring = false;

        while (in.hasRemaining()) {
            int start = in.position();
            int sizes = in.get();
            int idBytes = (sizes & 3) + 1, sizeBytes = (sizes >> 2 & 3) + 1, timeBytes = (sizes >> 4 & 7) + 1;
            // the robot can lose power in the middle of writing a record, that one is left out
            if (in.remaining() < idBytes + sizeBytes + timeBytes) break;
            int id = (int) number(in, idBytes);
            int size = (int) number(in, sizeBytes);
            long time = number(in, timeBytes);
            int end = in.position() + size;
            if (end > log.length) break;

            out.write(log, start, end - start);
            String name = names.get(id);
            if (id == 0) {
                if (in.get() == 0) {
                    int entry = in.getInt();
                    names.put(entry, text(in, in.getInt()));
                }
            } else if ("Info/Alliance".equals(name)) {
                alliance = Alliance.valueOf(text(in, size));
            } else if ("Pose/KnownPoint".equals(name)) {
                knownPoint = doubles(in, size);
            } else if ("KnownPoint/Measuring".equals(name)) {
                boolean now = in.get() != 0;
                if (measuring && !now) finish(errors, result);
                measuring = now;
            } else if ("Raw/Limelight".equals(name)) {
                frame = doubles(in, size);
            } else if ("Raw/OdometryAndTurret".equals(name)) {
                double[] loop = doubles(in, size);
                if (trackers.isEmpty()) {
                    int next = 1_000_000; // ids way past the log's own
                    for (Map.Entry<String, PoseFilter> f : filters.entrySet()) {
                        trackers.put(f.getKey(), new PoseTracker(alliance, f.getValue()));
                        start(out, next++, "Replayed/" + f.getKey(), time);
                    }
                }

                int next = 1_000_000;
                PoseTracker any = null;
                for (Map.Entry<String, PoseTracker> t : trackers.entrySet()) {
                    any = t.getValue();
                    any.replay(frame, loop);
                    pose(out, next++, PoseMath.onField(any.getFused(), alliance), time);
                    if (measuring) add(errors, t.getKey(), any.getFused(), knownPoint, alliance);
                    result.last.put(t.getKey(), any.getFused());
                }
                if (measuring && any != null) {
                    add(errors, "Odometry", any.getOdometry(), knownPoint, alliance);
                    if (any.hasNewLimelight()) add(errors, "Limelight", any.getLimelight(), knownPoint, alliance);
                }
                frame = null;
                result.loops++;
            }
            ((Buffer) in).position(end);
        }
        if (result.loops == 0)
            throw new IllegalArgumentException("no Raw/OdometryAndTurret in this log, it's from before the robot saved raw readings");
        result.log = out.toByteArray();
        return result;
    }

    private static void add(Map<String, Error> errors, String name, Pose pose, double[] knownPoint, Alliance alliance) {
        double[] p = PoseMath.onField(pose, alliance);
        Error e = errors.computeIfAbsent(name, n -> new Error());
        e.x += (p[0] - knownPoint[0]) / PoseMath.METERS_PER_INCH;
        e.y += (p[1] - knownPoint[1]) / PoseMath.METERS_PER_INCH;
        e.n++;
    }

    private static void finish(Map<String, Error> errors, Result result) {
        for (Map.Entry<String, Error> e : errors.entrySet()) {
            Error sum = e.getValue();
            result.inches.computeIfAbsent(e.getKey(), n -> new ArrayList<>()).add(Math.hypot(sum.x, sum.y) / sum.n);
        }
        errors.clear();
    }

    // ---------------- the .wpilog format, see WpiLogWriter ----------------

    private static long number(ByteBuffer in, int bytes) {
        long value = 0;
        for (int i = 0; i < bytes; i++) value |= (in.get() & 0xFFL) << (8 * i);
        return value;
    }

    private static String text(ByteBuffer in, int size) {
        byte[] bytes = new byte[size];
        in.get(bytes);
        return new String(bytes, StandardCharsets.UTF_8);
    }

    private static double[] doubles(ByteBuffer in, int size) {
        double[] values = new double[size / 8];
        for (int i = 0; i < values.length; i++) values[i] = in.getDouble();
        return values;
    }

    private static ByteBuffer record(int id, int size, long time) {
        ByteBuffer buf = ByteBuffer.allocate(17 + size).order(ByteOrder.LITTLE_ENDIAN);
        buf.put((byte) 0x7F).putInt(id).putInt(size).putLong(time);
        return buf;
    }

    private static void start(ByteArrayOutputStream out, int id, String name, long time) {
        byte[] n = name.getBytes(StandardCharsets.UTF_8), t = "struct:Pose2d".getBytes(StandardCharsets.UTF_8);
        ByteBuffer buf = record(0, 17 + n.length + t.length, time);
        buf.put((byte) 0).putInt(id).putInt(n.length).put(n).putInt(t.length).put(t).putInt(0);
        out.write(buf.array(), 0, buf.position());
    }

    private static void pose(ByteArrayOutputStream out, int id, double[] pose, long time) {
        ByteBuffer buf = record(id, 24, time);
        for (double v : pose) buf.putDouble(v);
        out.write(buf.array(), 0, buf.position());
    }
}
