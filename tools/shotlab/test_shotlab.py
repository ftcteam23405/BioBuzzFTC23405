"""Fake slow-mo video + fake robot log with known answers. Run: python -m unittest (from this folder)"""
import json
import math
import subprocess
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
import zipfile
from pathlib import Path
from unittest import mock

import cv2
import imageio_ffmpeg
import numpy as np

import links
import move
import shotlab
from analyze import G, LOOK_EVERY, Settings, Track, analyze, average, first_look, flying_parts, join_runs, \
    match_log, measure, read_log, robot_values, shooter_kp, summarize, sync
from hive import distances_in, filmed_to_opening

PX = 14          # px per inch
DRAG = 0.0014    # 1/in, about right for a holey ball
TIMES = [0.5, 1.3, 1.9, 3.0, 3.8, 4.9]
SPEEDS = [205, 209, 201, 207, 203, 208]
FLYWHEEL = [1455, 1475, 1435, 1465, 1445, 1470]
ANGLE = 60


def flight(speed, dt):
    """Positions in inches every dt, with gravity and drag."""
    x, y, a, sub = 0.0, 0.0, math.radians(ANGLE), 20
    vx, vy, out = speed * math.cos(a), speed * math.sin(a), []
    for _ in range(int(0.8 / dt)):
        out.append((x, y))
        for _ in range(sub):
            h, v = dt / sub, math.hypot(vx, vy)
            vx, vy = vx - DRAG * v * vx * h, vy - (G + DRAG * v * vy) * h
            x, y = x + vx * h, y + vy * h
    return out


def shake(i):
    """Handheld phone: slow drift plus wobble, px."""
    return 0.02 * i + 5 * math.sin(i / 40), 6 * math.sin(i / 55)


def make_video(path, real_fps=240, file_fps=30, size=(1280, 720), handheld=False, shots=len(SPEEDS)):
    rng = np.random.default_rng(1)
    w, h = size
    base = np.full((h, w, 3), 90, np.uint8)
    cv2.rectangle(base, (0, 560), (250, h), (110, 60, 190), -1)      # pink robot
    cv2.circle(base, (900, 650), 21, (20, 210, 235), -1)             # a pollen sitting still
    if handheld:  # stuff on the wall to hold on to, and a bright window behind the path
        for _ in range(120):
            x, y = int(rng.integers(0, w)), int(rng.integers(0, h))
            cv2.rectangle(base, (x, y), (x + 30, y + 20), int(rng.integers(40, 160)), -1)
        cv2.rectangle(base, (330, 100), (520, 420), (235, 235, 235), -1)
    grain = [rng.integers(-6, 7, (h // 4, w // 4, 1), np.int16).repeat(4, 0).repeat(4, 1) for _ in range(8)]
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), file_fps, size)
    paths = [flight(s, 1 / real_fps) for s in SPEEDS[:shots]]
    for i in range(int((TIMES[shots - 1] + 1.1) * real_fps)):
        f = base.copy()
        for start, p in zip(TIMES, paths):
            k = i - round(start * real_fps)
            if 0 <= k < len(p):
                c = (200 + p[k][0] * PX, 545 - p[k][1] * PX)
                # exact disc, cv2.circle draws them about a pixel too big
                x0, y0 = round(c[0]) - 25, max(round(c[1]) - 25, 0)
                patch = f[y0:y0 + 51, x0:x0 + 51]
                yy, xx = np.mgrid[y0:y0 + patch.shape[0], x0:x0 + patch.shape[1]]
                cover = np.clip(1.5 * PX - np.hypot(xx - c[0], yy - c[1]) + 0.5, 0, 1)[..., None]
                patch[:] = patch * (1 - cover) + np.array([20, 210, 235]) * cover
                for hx, hy in ((0, 0), (9, 5), (-8, 7), (3, -10)):   # holes
                    cv2.circle(f, (round(c[0] + hx), round(c[1] + hy)), 3, (20, 60, 70), -1)
        if handheld:
            dx, dy = shake(i)
            f = cv2.warpAffine(f, np.float32([[1, 0, dx], [0, 1, dy]]), size, borderMode=cv2.BORDER_REPLICATE)
        out.write(np.clip(f + grain[i % 8], 0, 255).astype(np.uint8))
    out.release()


def make_log(offset=7.3, extra=(2.0, 3.1, 20.0)):
    """50 hz log. Extra shots happen when the phone isn't filming."""
    events = sorted([(t + offset, f) for t, f in zip(TIMES, FLYWHEEL)] + [(t, 1450) for t in extra])
    rows = ["# hub_now_ms=2000000", "# start_ms=1000000", "t,target,velocity,power,battery,hood,distance,shooting"]
    for t in np.arange(0, 25, 0.02):
        v = 1450.0
        for e, f in events:
            if -0.3 < t - e <= 0:
                v = f
            elif 0 < t - e < 0.35:
                v = 1450 - 90 * (1 - (t - e) / 0.35)
        rows.append(f"{t:.4f},1450,{v:.0f},0.7,12.6,0.94,65,1")
    return "\n".join(rows)


class ShotLabTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir = tempfile.TemporaryDirectory()
        cls.video = Path(cls.dir.name) / "slow.mp4"
        make_video(cls.video)
        cls.result = analyze(cls.video, make_log(), Settings(yellow_in=3))

    @classmethod
    def tearDownClass(cls):
        cls.dir.cleanup()

    def test_speeds(self):
        self.assertEqual(len(self.result["shots"]), len(SPEEDS))
        for shot, true in zip(self.result["shots"], SPEEDS):
            self.assertAlmostEqual(shot["speed"] / true, 1, delta=0.03)
            self.assertAlmostEqual(shot["angle"], ANGLE, delta=1.5)

    def test_spread(self):
        self.assertAlmostEqual(self.result["groups"][0]["speed"]["sd"], np.std(SPEEDS, ddof=1), delta=1)

    def test_finds_slow_motion_rate(self):
        self.assertEqual(self.result["info"]["fps"], 240)

    def test_matches_robot_log(self):
        for shot, fly in zip(self.result["shots"], FLYWHEEL):
            self.assertAlmostEqual(shot["robot"]["velocity"], fly, delta=6)


class AverageTest(unittest.TestCase):
    @staticmethod
    def shots(rng, settings=(1300, 1450, 1600), each=5, follows=True):
        """Shots whose exit speed follows the flywheel (or doesn't), at a few settings."""
        out = []
        for target in settings:
            for v in rng.normal(target, 15, each):
                speed = 0.14 * (v if follows else target) + rng.normal(0, 0.4 if follows else 2)
                robot = dict(target=target, hood=0.8, velocity=v, dip=rng.normal(90, 5), battery=rng.normal(12.6, 0.05),
                             since=rng.uniform(1, 3), turret_moved=0.0, distance=None)
                out.append(dict(n=len(out) + 1, speed=speed, angle=60 + rng.normal(), noise=0.1,
                                angle_noise=0.05, robot=robot))
        return out

    def test_mean_and_standard_deviation(self):
        s = average([10, 11, 12, 13, 14])
        self.assertAlmostEqual(s["mean"], 12)
        self.assertAlmostEqual(s["sd"], 1.581, places=3)
        self.assertIsNone(average([10])["sd"])

    def test_settings_are_not_mixed(self):
        groups = summarize(self.shots(np.random.default_rng(1)))
        self.assertEqual([(g["target"], g["shots"]) for g in groups], [(1300, 5), (1450, 5), (1600, 5)])
        for g in groups:
            self.assertLess(g["speed"]["sd"], 5)  # 21 in/s apart, so mixing them would show


def real_log(balls, rng, seconds=None, current=True):
    """Like real ShooterTester runs: speed in steps of 20 that a ball only drops by about 30, a flywheel that
    overshoots and wanders, and a motor current that goes up by about 0.2 A."""
    t = np.cumsum(rng.uniform(0.014, 0.026, int((seconds or max(balls) + 4) / 0.02)))
    v = 1550 * (1 - np.exp(-t / 0.4)) + 45 * np.exp(-(t - 2) ** 2 / 0.3) + 12 * np.sin(1.3 * t + rng.uniform(0, 6))
    amps = 1.55 + 6 * np.exp(-t / 0.4) + 0.05 * np.sin(0.9 * t)
    for ball in balls:
        after = np.maximum(t - ball, 0)
        hit = np.minimum(after / 0.08, 1) * np.exp(-after / 0.6)
        v, amps = v - rng.uniform(30, 50) * hit, amps + rng.uniform(0.2, 0.32) * hit
    v = 20 * np.round((v + rng.normal(0, 9, len(t))) / 20)
    amps = amps + rng.normal(0, 0.06, len(t))
    rows = ["# start_ms=0", "t,target,velocity,power,battery,hood,distance,shooting,turret,current"]
    rows += [f"{a:.4f},1550,{b:.0f},0.75,11.6,0.8,nan,1,0,{c if current else math.nan:.2f}" for a, b, c in
             zip(t, v, amps)]
    return read_log("\n".join(rows))[0]


def controlled_log(kps, recorded=False):
    """Eight seconds per kP, a ball every second, with the power worked out the way Shooter.java does it."""
    rng = np.random.default_rng(2)
    rows = ["# start_ms=0", "t,target,velocity,power,battery,hood,distance,shooting" + (",kP" if recorded else "")]
    battery = 12.61
    for i, t in enumerate(np.arange(0, 8 * len(kps), 0.016)):
        kp = kps[int(t // 8)]
        v = 20 * round((1520 - 90 * math.exp(-(t % 1) / 0.3) + rng.normal(0, 8)) / 20)
        power = min((0.1408 + 0.0003874 * 1500 + kp * (1500 - v)) * 12 / battery, 1)
        if i % 30 == 0:
            battery = 12.6 + rng.normal(0, 0.05)  # read again after the power was set
        rows.append(f"{t:.4f},1500,{v},{power:.4f},{battery:.4f},0.7,nan,1" + (f",{kp:.7f}" if recorded else ""))
    return "\n".join(rows)


class ShotLogTest(unittest.TestCase):
    def test_kp_from_the_recording(self):
        log = read_log(controlled_log([0.000242, 0.0062], recorded=True))[0]
        self.assertEqual([shooter_kp(log, t) for t in (4, 12)], [(0.000242, False), (0.0062, False)])

    def test_known_kp_added_to_an_older_recording(self):
        log = read_log("# kP=0.0062318\n" + controlled_log([0.0062318]))[0]
        self.assertEqual(shooter_kp(log, 4), (0.00623, False))

    def test_kp_worked_out_for_older_recordings(self):
        log = read_log(controlled_log([0.0005, 0.0024, 0.0062]))[0]
        for t, kp in ((4, 0.0005), (12, 0.0024), (20, 0.0062)):
            for shot in np.arange(t - 1, t + 1, 0.3):
                self.assertEqual(shooter_kp(log, shot), (kp, True))

    def test_shots_with_almost_the_same_kp_are_averaged_together(self):
        def shot(n, kp, worked_out):
            return dict(n=n, speed=200 + n, angle=60, noise=0.1,
                        robot=dict(target=1500, hood=0.7, velocity=1500, kp=kp, kp_worked_out=worked_out))
        kps = [(0.000501, True), (0.0005, True), (0.0005, True), (0.00623, True), (0.00623, True), (0.0062, False)]
        groups = summarize([shot(i, *k) for i, k in enumerate(kps)])
        self.assertEqual([(g["kp"], g["shots"]) for g in groups], [(0.0005, 3), (0.0062, 3)])

    def test_kp_is_left_out_when_unknown(self):
        log = read_log(controlled_log([0.0024]))[0]
        log["power"] = np.random.default_rng(3).uniform(0.6, 0.8, len(log["t"]))
        self.assertEqual(shooter_kp(log, 4), (None, False))
        self.assertEqual(shooter_kp(read_log(make_log())[0], 9.3)[0], None)

    def test_values_of_each_shot(self):
        """A ShooterTester run: no goal distance, and the turret gets knocked by the second shot."""
        rows = ["# start_ms=0", "t,target,velocity,power,battery,hood,distance,shooting,turret"]
        for t in np.arange(0, 6, 0.02):
            v = 1450 - sum(60 for e in (2, 4.5) if 0 < t - e < 0.35)
            rows.append(f"{t:.4f},1450,{v:.0f},0.7,12.5,0.8,nan,1,{10 if t > 4.55 else 0}")
        log = read_log("\n".join(rows))[0]
        first, second = robot_values(log, 2.0, None), robot_values(log, 4.5, 2.0)
        self.assertEqual((first["since"], first["distance"], first["turret_moved"]), (None, None, 0))
        self.assertAlmostEqual(first["velocity"], 1450, delta=1)
        self.assertAlmostEqual(second["since"], 2.5, delta=0.01)
        self.assertAlmostEqual(first["dip"], 60, delta=2)
        self.assertAlmostEqual(second["turret_moved"], 13.6, delta=0.1)
        json.dumps([first, second], allow_nan=False)  # the page can't read nan
        # the servo turret is logged in degrees
        log = read_log("\n".join(rows).replace("shooting,turret", "shooting,turret_deg"))[0]
        self.assertAlmostEqual(robot_values(log, 4.5, 2.0)["turret_moved"], 10, delta=0.01)

    def runs(self, gaps, **kwargs):
        """How often 5 filmed shots end up at the right and at a wrong time in a log with a few more balls in it."""
        rng, right, wrong = np.random.default_rng(0), 0, 0
        for _ in range(60):
            balls = 4 + np.cumsum(rng.uniform(*gaps, 7))
            shots = [dict(video_t=float(b - balls[1] + 1 + rng.normal(0, 0.01))) for b in balls[1:6]]
            truth = balls[1] - 1
            found, _ = sync(shots, real_log(balls, rng, **kwargs), clock_offset=truth + rng.uniform(-2, 2))
            if found:
                good = abs(found[0] - shots[0]["video_t"] - truth) < 0.12
                right, wrong = right + good, wrong + (not good)
        return right, wrong

    def test_real_flywheel(self):
        right, wrong = self.runs((1, 3))
        self.assertGreater(right, 55)
        self.assertEqual(wrong, 0)

    def test_without_motor_current(self):
        right, wrong = self.runs((1, 3), current=False)
        self.assertGreater(right, 40)
        self.assertLess(wrong, 2)

    def test_rapid_fire_after_single_shots(self):
        """Four balls 0.1 s apart look like one in the log. The single shots before them tell when they were."""
        rng = np.random.default_rng(1)
        balls = [5.5, 7.4, 9.6, 12, 12.1, 12.2, 12.3]
        found, _ = sync([dict(video_t=b - 4) for b in balls], real_log(balls, rng), clock_offset=5)
        self.assertEqual(len(found), 7)
        np.testing.assert_allclose(list(found.values()), balls, atol=0.06)

    def test_bursts_with_a_few_single_shots(self):
        right = wrong = 0
        for seed in range(40):
            rng = np.random.default_rng(seed)
            singles = 5 + np.cumsum(rng.uniform(1, 2.5, 3))
            starts = singles[-1] + np.cumsum(rng.uniform(2, 4, 3))
            balls = [*singles, *(b + i * 0.12 for b in starts for i in range(4))]
            found, _ = sync([dict(video_t=b - 4) for b in balls], real_log(balls, rng), clock_offset=5)
            if found:
                good = len(found) == 15 and abs(found[0] - balls[0]) < 0.12
                right, wrong = right + good, wrong + (not good)
        self.assertGreater(right, 38)
        self.assertEqual(wrong, 0)

    def test_one_video_of_two_runs(self):
        """The opmode was stopped and started again while the phone kept filming."""
        rng = np.random.default_rng(2)
        runs = {0: [5.5, 7.4, 9.6, 12], 30: [6, 6.12, 6.24, 6.36]}  # when each run started, and its balls
        logs = []
        for start, balls in runs.items():
            log = real_log(balls, rng)
            rows = [",".join(log)] + [",".join(map(str, row)) for row in zip(*log.values())]
            logs.append(("\n".join([f"# start_ms={start * 1000}", "# hub_now_ms=60000"] + rows), 1060.0))
        shots = [dict(video_t=start + b - 3.0) for start, balls in runs.items() for b in balls]
        info = dict(clock=1000 + 3 + 40, duration=40)
        self.assertIsNone(join_runs(info, logs[:1]))
        found, message = match_log(shots, info, *join_runs(info, logs))
        self.assertEqual(sum("robot" in s for s in found), 8, message)
        self.assertAlmostEqual(found[4]["robot"]["t"], 36, delta=0.12)
        joined = join_runs(info, logs)
        self.assertEqual(links.runs_of(joined[0], found), [0, 30000])
        self.assertEqual(join_runs(info, [joined, *logs]), joined)

    def test_one_shot_is_placed_by_the_clock(self):
        rng, right, wrong, luck = np.random.default_rng(0), 0, 0, 0
        for _ in range(60):
            log = real_log([6, 20, 22.5, 24], rng)
            found, _ = sync([dict(video_t=2.0)], log, clock_offset=4 + rng.uniform(-2, 2))
            right += bool(found) and abs(found[0] - 6) < 0.15
            wrong += bool(found) and abs(found[0] - 6) >= 0.15
            luck += bool(sync([dict(video_t=2.0)], log, clock_offset=11)[0])  # nothing was shot around then
        self.assertGreater(right, 45)
        self.assertLess(wrong, 2)
        self.assertLess(luck, 4)
        self.assertEqual(sync([dict(video_t=2.0)], log)[0], {})

    def test_even_shots_need_the_clock(self):
        rng = np.random.default_rng(0)
        log = real_log(np.arange(3, 60, 5), rng)
        shots = [dict(video_t=float(t)) for t in range(0, 20, 5)]
        self.assertEqual(sync(shots, log)[0], {})
        self.assertAlmostEqual(sync(shots, log, clock_offset=13.5)[0][0], 13, delta=0.12)

    def test_another_run_is_not_matched(self):
        rng = np.random.default_rng(0)
        near = far = unknown = 0
        for _ in range(60):
            shots = [dict(video_t=float(t)) for t in np.cumsum(rng.uniform(0.5, 2.5, 5))]
            log = real_log(5 + np.cumsum(rng.uniform(0.5, 6, 12)), rng)
            far += bool(sync(shots, log, clock_offset=600)[0])
            near += bool(sync(shots, log, clock_offset=10)[0])
            unknown += bool(sync(shots, log)[0])
        self.assertEqual(far, 0)
        self.assertLess(near, 3)
        self.assertLess(unknown, 3)


class HandheldTest(unittest.TestCase):
    def test_shaky_phone(self):
        with tempfile.TemporaryDirectory() as folder:
            video = Path(folder) / "shaky.mp4"
            make_video(video, handheld=True, shots=2)
            result = analyze(video, cfg=Settings(yellow_in=3))
        self.assertTrue(result["info"]["shaky"])
        self.assertEqual(len(result["shots"]), 2)
        for shot, true in zip(result["shots"], SPEEDS):
            self.assertAlmostEqual(shot["speed"] / true, 1, delta=0.03)
            self.assertAlmostEqual(shot["angle"], ANGLE, delta=1.5)

        # drawn over the video, the path has to be on the ball in every frame, shake included
        overlay = result["overlay"]
        for shot, speed, start in zip(overlay["shots"], SPEEDS, TIMES):
            ball = flight(speed, 1 / 240)
            for frame, point in zip(shot["frames"], shot["path"]):
                x, y = ball[frame - round(start * 240)]
                dx, dy = shake(frame)
                seen = np.reshape(overlay["moves"][frame], (2, 3)) @ [*point, 1]
                self.assertLess(math.dist(seen, (200 + x * PX + dx, 545 - y * PX + dy)), 2)


class PageTest(unittest.TestCase):
    """Shot Lab with an empty folder for its videos."""
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.enterContext(mock.patch.object(shotlab, "DATA", Path(folder.name)))
        self.addCleanup(shotlab.jobs.clear)
        self.addCleanup(shotlab.measured.clear)
        self.addCleanup(shotlab.compared.clear)
        self.addCleanup(shotlab.scales.clear)
        self.server = shotlab.ThreadingHTTPServer(("127.0.0.1", 0), shotlab.Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def video(self, status):
        job = shotlab.new_job("clip.mp4", status)
        for name in ("video.mp4", "play.mp4", "start.jpg"):
            Path(job["path"]).with_name(name).write_bytes(b"x")
        return job


class PlayableCopyTest(unittest.TestCase):
    def test_makes_one_copy_at_a_time_and_keeps_it(self):
        running, most, made = [], [], []

        def convert(job, source, to):
            running.append(job["id"])
            most.append(len(running))
            time.sleep(0.05)
            to.write_bytes(b"copy")
            made.append(job["id"])
            running.remove(job["id"])

        with tempfile.TemporaryDirectory() as folder, mock.patch.object(shotlab, "convert", convert):
            videos = []
            for name in ("1", "2", "3"):
                (Path(folder) / name).mkdir()
                videos.append(dict(id=name, path=str(Path(folder) / name / "video.mp4")))
            for _ in range(2):  # the second time is like after a restart
                threads = [threading.Thread(target=shotlab.make_playable, args=(v,)) for v in videos]
                for t in threads:
                    t.start()
                for t in threads:
                    t.join()
        self.assertEqual(max(most), 1)
        self.assertEqual(sorted(made), ["1", "2", "3"])
        self.assertEqual([v["copy"] for v in videos], ["ready"] * 3)


class DeleteTest(PageTest):
    def delete(self, job):
        url = f"http://127.0.0.1:{self.server.server_port}/api/delete"
        with urllib.request.urlopen(url, job["id"].encode(), timeout=10) as answer:
            return answer.status

    def test_delete_removes_only_that_video(self):
        gone, kept = self.video("done"), self.video("done")
        self.assertEqual(self.delete(gone), 200)
        self.assertEqual(list(shotlab.jobs), [kept["id"]])
        self.assertEqual([f.name for f in shotlab.DATA.iterdir()], [kept["id"]])
        self.assertEqual(self.delete(gone), 200)  # pressing it twice is fine

    def test_a_video_being_measured_is_kept(self):
        job = self.video("working")
        with self.assertRaises(urllib.error.HTTPError) as refused:
            self.delete(job)
        self.assertEqual(refused.exception.code, 409)
        refused.exception.close()
        self.assertTrue(Path(job["path"]).exists())
        self.assertEqual(job["status"], "working")


class KeepResultsTest(PageTest):
    def test_a_video_keeps_its_robot_log(self):
        rng = np.random.default_rng(0)
        balls = [5, 7.2, 9.9, 12]
        log = real_log(balls, rng)
        rows = ["# start_ms=0", ",".join(log)] + [",".join(map(str, row)) for row in zip(*log.values())]
        other = ["# start_ms=0", ",".join(log)] + [r.replace("1550.0", "1300.0") for r in rows[2:200]]
        shots = [dict(n=i + 1, color="yellow", width_px=30, video_t=b - 4, speed=200 + i, angle=60, noise=0.1,
                      angle_noise=0.1, frames=100, path=[], path_frames=[]) for i, b in enumerate(balls)]
        info = dict(clock=None, duration=9, fps=240, file_fps=30, bounces=0, slow=0, small=0, gravity=425, shaky=False)
        job = self.video("done")
        saved = json.dumps(dict(name="a.mp4", shots=shots, info=info))
        Path(job["path"]).with_name("measured.json").write_text(saved)
        self.addCleanup(shotlab.measured.clear)
        self.addCleanup(shotlab.work.queue.clear)
        with mock.patch.object(shotlab, "fetch_log"), \
                mock.patch.object(shotlab, "log", dict(source="robot", when=None)):
            shotlab.jobs.clear()
            shotlab.load_videos()  # like after a restart
            self.assertEqual(shotlab.work.get(timeout=1), (job["id"], False))
            for text in (rows, other):  # the second time, the robot only has the next run's log
                shotlab.log["text"] = "\n".join(text)
                shotlab.compare(shotlab.jobs[job["id"]])
                result = shotlab.jobs[job["id"]]["result"]
                self.assertEqual(sum("robot" in s for s in result["shots"]), 4, result["sync"])
            url = f"http://127.0.0.1:{self.server.server_port}/api/leave_out"
            urllib.request.urlopen(url, json.dumps(dict(id=job["id"], shot=2)).encode(), timeout=10).close()
            self.assertEqual(len(shotlab.jobs[job["id"]]["result"]["shots"]), 3)  # right away
            shotlab.jobs.clear()
            shotlab.load_videos()
            shotlab.fetch_log.reset_mock()
            shotlab.compare(shotlab.jobs[job["id"]])
            shotlab.fetch_log.assert_not_called()  # it has its log, and asking a robot that's off takes seconds
        self.assertEqual([s["n"] for s in shotlab.jobs[job["id"]]["result"]["shots"]], [1, 3, 4])


    def test_measuring_again_remembers_what_was_left_out(self):
        job = self.video("done")
        old, new = [dict(shots=[dict(n=i + 1, video_t=t) for i, t in enumerate(times)])
                    for times in ((1, 2, 3.0), (2.01, 3))]
        new.update(info=dict(frames=9, look_seconds=1, frames_measured=5, measure_seconds=1), overlay={})
        self.addCleanup(shotlab.measured.clear)
        shotlab.measured[job["id"]] = old
        job["left_out"] = [2]
        with mock.patch.object(shotlab, "measure_video", return_value=new):
            shotlab.measure_job(job)
        self.assertEqual(job["left_out"], [1])


class TogetherTest(PageTest):
    def test_marks_videos_from_an_old_camera_position(self):
        for widths, known, marked in (((25.2, 25.6), None, []), ((25.2, 29.4), None, ["0.mp4"]),
                                      ((25.2, 25.6), 10, ["0.mp4"])):
            shotlab.jobs.clear()
            for i, w in enumerate(widths):
                shots = AverageTest.shots(np.random.default_rng(i), settings=(1500,))
                info = dict(shared_px=dict(yellow=w), px_per_inch=known if i else None, gravity=425)
                job = dict(id=str(i), name=f"{i}.mp4", status="done", left_out=[],
                           result=dict(shots=shots, info=info))
                shotlab.jobs[str(i)] = job
            self.assertEqual(shotlab.all_together()["other_spot"], marked)


class WholeVideoTest(PageTest):
    def test_a_video_can_be_left_out_of_the_averages(self):
        for i, gravity in enumerate((425, 420, 330)):
            shots = AverageTest.shots(np.random.default_rng(i), settings=(1500,))
            job = shotlab.new_job(f"{i}.mp4", "done")
            job["result"] = dict(shots=shots, info=dict(shared_px=dict(yellow=25.0), gravity=gravity))
            shotlab.measured[job["id"]] = {}
        before = shotlab.all_together()
        self.assertEqual((before["videos"], before["wrong_gravity"]), (3, ["2.mp4"]))
        url = f"http://127.0.0.1:{self.server.server_port}/api/leave_out"
        with mock.patch.object(shotlab, "compare"):
            urllib.request.urlopen(url, json.dumps(dict(id=job["id"], shot=0)).encode(), timeout=10).close()
        after = shotlab.all_together()
        self.assertEqual((after["videos"], after["wrong_gravity"]), (2, []))
        self.assertLess(after["groups"][0]["shots"], before["groups"][0]["shots"])
        self.assertEqual(json.loads(Path(job["path"]).with_name("left_out.json").read_text()), [0])


class SameSpotTest(PageTest):
    """Videos filmed from the same spot share one ball width, because the light changes how wide the ball looks."""
    @staticmethod
    def background(zoom=1.0, shift=0, light=1.0):
        rng = np.random.default_rng(0)
        picture = np.full((720, 1280, 3), 120, np.uint8)
        for _ in range(250):
            x, y = int(rng.integers(0, 1280)), int(rng.integers(0, 720))
            size = [int(v) for v in rng.integers(10, 90, 2)]
            cv2.rectangle(picture, (x, y), (x + size[0], y + size[1]), [int(c) for c in rng.integers(0, 255, 3)], -1)
        move = np.float32([[zoom, 0, 640 * (1 - zoom) + shift], [0, zoom, 360 * (1 - zoom)]])
        picture = cv2.convertScaleAbs(cv2.warpAffine(picture, move, (1280, 720)), alpha=light)
        return cv2.imencode(".jpg", picture)[1].tobytes()

    def filmed(self, width, picture, status="done"):
        job = self.video(status)
        Path(job["path"]).with_name("start.jpg").write_bytes(picture)
        shots = [dict(n=n, color="yellow", video_t=n, speed=6000 / width, angle=60, noise=0.1, angle_noise=0.1,
                      width_px=width, frames=50, late=False, path=[], path_frames=[]) for n in range(1, 6)]
        info = dict(fps=240, gravity=12000 / width, clock=None, bounces=0, slow=0, small=0, shaky=False)
        shotlab.measured[job["id"]] = dict(shots=shots, info=info)
        with mock.patch.object(shotlab, "fetch_log"):
            shotlab.compare(job)
        return job

    def speeds(self, *jobs):
        return [round(j["result"]["groups"][0]["speed"]["mean"], 1) for j in jobs]

    def test_same_spot_shares_a_width_and_a_moved_phone_does_not(self):
        jobs = [self.filmed(30, self.background()), self.filmed(31.2, self.background(zoom=1.012, light=0.8)),
                self.filmed(28.6, self.background(shift=2)), self.filmed(33, self.background(zoom=1.1))]
        self.assertEqual(self.speeds(*jobs), [200, 200, 200, 181.8])
        self.assertAlmostEqual(jobs[1]["result"]["info"]["gravity"], 400, delta=0.1)
        self.assertEqual([j["result"]["info"]["same_spot"] for j in jobs], [3, 3, 3, 1])

    def test_an_object_of_known_size_gives_the_scale(self):
        folder = shotlab.DATA / "scales"
        folder.mkdir()
        (folder / "new spot.jpg").write_bytes(self.background())
        (folder / "new spot.json").write_text(json.dumps(dict(px_per_inch=10)))  # so the ball should be 28 px
        jobs = [self.filmed(30, self.background()), self.filmed(31.2, self.background()),
                self.filmed(33, self.background(zoom=1.1))]
        self.assertEqual(self.speeds(*jobs), [214.3, 214.3, 181.8])

    def test_known_size_only_has_to_match_one_video_from_the_spot(self):
        folder = shotlab.DATA / "scales"
        folder.mkdir()
        (folder / "a.jpg").write_bytes(self.background(shift=40))  # over the limit from the first, not from the second
        (folder / "a.json").write_text(json.dumps(dict(px_per_inch=10)))
        jobs = [self.filmed(30, self.background()), self.filmed(30, self.background(shift=20))]
        self.assertEqual(self.speeds(*jobs), [214.3, 214.3])

    def test_an_object_held_too_far_back_is_not_used(self):
        folder = shotlab.DATA / "scales"
        folder.mkdir()
        (folder / "wall.jpg").write_bytes(self.background())
        (folder / "wall.json").write_text(json.dumps(dict(px_per_inch=8.165)))  # the balls would fall at 525
        job = self.filmed(30, self.background())
        self.assertEqual(self.speeds(job), [200])
        self.assertEqual(job["result"]["info"]["px_per_inch"], 0)

    def test_deleting_a_video_updates_the_others(self):
        jobs = [self.filmed(30, self.background()), self.filmed(31.2, self.background())]
        self.assertEqual(self.speeds(*jobs), [196.1, 196.1])
        shotlab.delete_job(jobs[1])
        self.assertEqual(self.speeds(jobs[0]), [200])

    def test_a_video_being_measured_again_is_left_alone(self):
        first = self.filmed(30, self.background())
        first["status"] = "working"
        self.filmed(31.2, self.background())
        self.assertEqual(first["status"], "working")


class HiveTest(unittest.TestCase):
    @staticmethod
    def shot(speed, angle, seconds=2.0):
        """No drag, so the answer can be worked out."""
        t, a = np.arange(0, seconds, 1 / 240), math.radians(angle)
        return np.column_stack([speed * math.cos(a) * t, speed * math.sin(a) * t - G / 2 * t * t])

    def test_which_distances_go_in(self):
        speed, angle, height = 235, 70, 16
        near, far = distances_in(self.shot(speed, angle), 240, height, 2.8)
        # where the middle of the ball is when it's level with the middle of the opening, on the way down
        vx, vy, up = speed * math.cos(math.radians(angle)), speed * math.sin(math.radians(angle)), 59.56 - height
        middle = vx * (vy + math.sqrt(vy ** 2 - 2 * G * up)) / G - 3.5 + 0.85  # 3.5 in behind the bottom edge
        self.assertTrue(near < middle < far)
        self.assertAlmostEqual((near + far) / 2, middle, delta=1.5)
        self.assertTrue(4 < far - near < 12)
        smaller = distances_in(self.shot(speed, angle), 240, height, 0.1)
        self.assertGreater(smaller[1] - smaller[0], far - near + 2)

    def test_distances_start_at_the_robots_center(self):
        path = self.shot(235, 70)
        now = distances_in(path, 240, 16, 2.8)
        with mock.patch("hive.EXIT_FROM_CENTER", 10.85):  # as if the ball left the shooter 10 in further forward
            self.assertEqual(distances_in(path, 240, 16, 2.8), [d + 10 for d in now])

    def test_a_path_that_ends_early_goes_on(self):
        whole = distances_in(self.shot(235, 70), 240, 16, 2.8)
        for seen, all_of_it in zip(distances_in(self.shot(235, 70, 0.55), 240, 16, 2.8), whole):
            self.assertAlmostEqual(seen, all_of_it, delta=2)  # drag, which this test's path doesn't have
        self.assertIsNone(distances_in(self.shot(235, 70, 0.1), 240, 16, 2.8))

    def test_only_counts_on_the_way_down(self):
        near, _ = distances_in(self.shot(235, 62), 240, 16, 2.8)
        self.assertGreater(near, 60)  # it can also go in from 28 in away, going up

    def test_knows_if_it_was_filmed_to_the_opening(self):
        for seconds, filmed in ((0.5, False), (1.1, True)):
            self.assertEqual(filmed_to_opening(self.shot(235, 70, seconds).tolist(), 16), filmed)
        self.assertFalse(filmed_to_opening(self.shot(150, 70).tolist(), 16))  # never got that high

    def test_too_slow_never_goes_in(self):
        self.assertEqual(distances_in(self.shot(150, 70), 240, 16, 2.8), [])


class HiveOnVideosTest(PageTest):
    def test_exit_height_changes_every_video(self):
        inch = 2.8 / 30
        path = [[640 - x / inch, 600 - y / inch] for x, y in HiveTest.shot(245, 70, 0.8)]  # flies to the left
        info = dict(shared_px=dict(yellow=30), fps=240)
        shots = [dict(late=False, path=path, color="yellow")]
        shotlab.add_hive(shots, info)
        self.assertEqual(info["hive"]["side"], -1)
        self.assertEqual(shots[0]["hive"], distances_in(HiveTest.shot(245, 70, 0.8), 240, 14.3, 2.8))
        self.assertGreater(shots[0]["rest"][0][1], shots[0]["path"][-1][1])
        url = f"http://127.0.0.1:{self.server.server_port}/api/exit_height"
        urllib.request.urlopen(url, b"15.3", timeout=10).close()
        higher = shots[0]["hive_higher"]
        shotlab.add_hive(shots, info)
        self.assertEqual(shots[0]["hive"], higher)
        with self.assertRaises(urllib.error.HTTPError):
            urllib.request.urlopen(url, b"nan", timeout=10)


class MoveTest(PageTest):
    """Taking everything to another computer."""
    def test_everything_comes_along_and_nothing_is_overwritten(self):
        url = f"http://127.0.0.1:{self.server.server_port}"
        jobs = [self.video("done"), self.video("done"), self.video("copying")]
        for job in jobs[:2]:
            Path(job["path"]).with_name("left_out.json").write_text("[3]")
        for name in ("logs/100.json", "scales/new spot.jpg"):
            (shotlab.DATA / name).parent.mkdir(exist_ok=True)
            (shotlab.DATA / name).write_bytes(b"saved")
        saved = urllib.request.urlopen(url + "/everything.zip").read()

        with tempfile.TemporaryDirectory() as other, mock.patch.object(shotlab, "DATA", Path(other)):
            shotlab.jobs.clear()
            here = Path(other) / jobs[0]["id"]
            here.mkdir()
            (here / "video.mp4").write_bytes(b"x")
            (here / "left_out.json").write_text("[5]")
            asked = urllib.request.Request(url + "/api/everything", saved)
            self.assertEqual(json.loads(urllib.request.urlopen(asked).read())["new"], 1)
            self.assertEqual(list(shotlab.jobs), [j["id"] for j in jobs[:2]])
            self.assertEqual((here / "left_out.json").read_text(), "[5]")
            self.assertEqual((Path(other) / jobs[1]["id"] / "left_out.json").read_text(), "[3]")
            self.assertEqual((Path(other) / "scales/new spot.jpg").read_bytes(), b"saved")
            self.assertEqual(list(Path(other).rglob("*.part")), [])
            with self.assertRaises(urllib.error.HTTPError):  # a download that was cut off
                urllib.request.urlopen(urllib.request.Request(url + "/api/everything", saved[:-30]))

    def test_loading_again_finishes_a_video_that_was_cut_off(self):
        job = self.video("done")
        with tempfile.TemporaryDirectory() as folder:
            file, data = Path(folder) / "all.zip", Path(folder) / "data"
            move.save_all(shotlab.DATA, file)
            (data / job["id"]).mkdir(parents=True)
            (data / job["id"] / "start.jpg").write_bytes(b"x")
            self.assertEqual(move.load_all(data, file), {job["id"]})
            self.assertTrue((data / job["id"] / "video.mp4").exists())
            self.assertEqual(move.load_all(data, file), set())

    def test_names_in_the_file_cant_leave_the_folder(self):
        with tempfile.TemporaryDirectory() as folder:
            file, data = Path(folder) / "bad.zip", Path(folder) / "data"
            with zipfile.ZipFile(file, "w") as z:
                for name in ("../out.json", "logs/../../out.json", "/tmp/out.json", "1/run.py"):
                    z.writestr(name, "x")
            self.assertEqual(move.load_all(data, file), set())
            self.assertEqual([f.name for f in Path(folder).iterdir()], ["bad.zip"])


class LinkLogsTest(PageTest):
    """Marking the logs in RobotLogs/info that a video goes with."""
    def setUp(self):
        super().setUp()
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.info = Path(folder.name)
        self.enterContext(mock.patch.object(links, "INFO", self.info))
        for name, start in (("a", 100_000), ("b", 200_000), ("c", 300_000)):
            (self.info / f"{name}.json").write_text(json.dumps(dict(started=start, note="hi " + name)))

    def filmed(self, name, times):
        job = self.video("done")
        job.update(name=name, result=dict(shots=[dict(robot=dict(t=t)) for t in times]))
        text = "\n".join(["# start_ms=100900", "# start_ms_2=200900", "t,target,velocity,battery,hood,distance,shooting"]
                         + [f"{t},1500,1500,12,0.8,nan,1" for t in range(130)])
        Path(job["path"]).with_name("log.json").write_text(json.dumps(dict(text=text)))
        return job

    def marks(self):
        return {f.stem: json.loads(f.read_text()).get("shot_lab") for f in self.info.glob("*.json")}

    def test_only_the_runs_with_shots_are_marked(self):
        one, both = self.filmed("one.mp4", [5, 8]), self.filmed("both.mp4", [20, 105])
        shotlab.link_logs()
        self.assertEqual(self.marks(), dict(a=["both.mp4", "one.mp4"], b=["both.mp4"], c=None))
        self.assertEqual((one["robot_logs"], both["robot_logs"]), (["a"], ["a", "b"]))
        self.assertEqual(json.loads((self.info / "a.json").read_text())["note"], "hi a")

    def test_waits_for_a_file_that_is_open(self):
        self.filmed("one.mp4", [5])
        real, tries = Path.replace, []

        def busy_once(path, target):
            tries.append(target)
            if len(tries) == 1:
                raise PermissionError
            return real(path, target)
        with mock.patch.object(Path, "replace", busy_once):
            shotlab.link_logs()
        self.assertEqual(self.marks()["a"], ["one.mp4"])

    def test_a_deleted_video_is_taken_off_but_other_computers_stay(self):
        (self.info / "a.json").write_text(json.dumps(dict(started=100_000, shot_lab=["other computer.mp4"])))
        job = self.filmed("one.mp4", [5])
        shotlab.link_logs()
        self.assertEqual(self.marks()["a"], ["one.mp4", "other computer.mp4"])
        job["status"] = "loading"  # after a relaunch
        shotlab.link_logs()
        self.assertEqual(self.marks()["a"], ["one.mp4", "other computer.mp4"])
        del shotlab.jobs[job["id"]]
        shotlab.link_logs()
        self.assertEqual(self.marks()["a"], ["other computer.mp4"])


class RobotRunsTest(PageTest):
    def test_an_earlier_run_is_found_by_the_clocks(self):
        """Three runs were done before the first one's video was measured."""
        rng, clock = np.random.default_rng(0), 1_700_000_000
        balls = [5, 7.2, 9.9, 12]
        for run in range(3):
            log = real_log(balls if run == 0 else 4 + np.cumsum(rng.uniform(1.5, 3, 5)), rng)
            start = clock + 60 * run
            rows = [f"# hub_now_ms={1000 * start + 40000}", f"# start_ms={1000 * start}", ",".join(log)]
            rows += [",".join(map(str, row)) for row in zip(*log.values())]
            shotlab.keep_log(dict(text="\n".join(rows), when=start + 40, source="robot"))
        self.assertEqual(len(list((shotlab.DATA / "logs").iterdir())), 3)
        job = self.video("done")
        info = dict(clock=clock + 13, duration=9, fps=240, file_fps=30, bounces=0, slow=0, small=0, gravity=425,
                    shaky=False)
        shots = [dict(n=i + 1, color="yellow", width_px=30, video_t=b - 4, speed=200, angle=60, noise=0.1,
                      angle_noise=0.1, frames=100, path=[], path_frames=[]) for i, b in enumerate(balls)]
        shotlab.measured[job["id"]] = dict(shots=shots, info=info)
        self.addCleanup(shotlab.measured.clear)
        last = dict(json.loads((shotlab.DATA / "logs" / f"{1000 * (clock + 120)}.json").read_text()))
        with mock.patch.object(shotlab, "fetch_log"), mock.patch.object(shotlab, "log", last):
            shotlab.compare(job)
        found = [s["robot"]["t"] for s in job["result"]["shots"]]
        np.testing.assert_allclose(found, balls, atol=0.1)


class FrameTimesTest(unittest.TestCase):
    def test_uneven_frame_times_are_read_from_the_video(self):
        # phones don't space frames perfectly. here the first 20 frames are twice as long as the rest
        true = [i / 15 if i < 20 else (i + 20) / 30 for i in range(60)]
        with tempfile.TemporaryDirectory() as folder:
            video, frame = Path(folder) / "uneven.mp4", np.full((90, 160, 3), 90, np.uint8)
            subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                            "-s", "160x90", "-r", "30", "-i", "-", "-vf", "setpts='if(lt(N,20),N*2,N+20)/30/TB'",
                            "-fps_mode", "vfr", "-c:v", "libx264", str(video)],
                           input=frame.tobytes() * 60, check=True)
            times = first_look(video, lambda p: None).times
        np.testing.assert_allclose(times, true, atol=0.002)


class FlyingPartsTest(unittest.TestCase):
    """Picking the frames to measure from the balls seen in every 6th one, at 240 fps and 14 px across."""

    @staticmethod
    def seen(flights, looks=800, extra=lambda k: [], fps=240):
        """flights: (first look, speed in/s, angle). Extra: other things that look like balls in look k."""
        rng, out = np.random.default_rng(3), []
        for k in range(looks):
            balls = list(extra(k))
            for start, speed, angle in flights:
                t = (k - start) * LOOK_EVERY / fps
                x = speed * math.cos(math.radians(angle)) * t
                y = speed * math.sin(math.radians(angle)) * t - G / 2 * t * t
                if t >= 0 and x < 90 and y >= 0:
                    balls.append(("yellow", 60 + 5 * x + rng.normal(0, .4), 330 - 5 * y + rng.normal(0, .4), 14))
            # specks that flicker
            balls += [("yellow", *rng.uniform((0, 0), (640, 360)), rng.uniform(4, 9))
                      for _ in range(rng.integers(0, 4))]
            out.append(balls)
        return out

    def check(self, seen, flights, most, fps=240):
        parts = flying_parts(seen, len(seen) * LOOK_EVERY)
        for start, speed, angle in flights:
            up = 2 * speed * math.sin(math.radians(angle)) / G * fps
            end = start * LOOK_EVERY + min(up, 90 / (speed * math.cos(math.radians(angle))) * fps)
            self.assertTrue(any(a <= start * LOOK_EVERY and b >= end - LOOK_EVERY for a, b in parts), (start, parts))
        self.assertLess(sum(b - a for a, b in parts), most * len(seen) * LOOK_EVERY)

    def test_specks_and_a_held_ball_are_skipped(self):
        def held(k):  # carried around slowly, never still
            return [("yellow", 300 + 40 * math.sin(k / 9), 200 + 15 * math.cos(k / 4), 13)]
        flights = [(100, 187, 68), (190, 200, 70), (300, 250, 74), (420, 200, 45), (600, 240, 66)]
        self.check(self.seen(flights, extra=held), flights, 0.45)

    def test_many_specks_that_flicker_in_place(self):
        """Like the real 19:00 video, where some of them lined up like a flight all the time."""
        rng = np.random.default_rng(0)
        spots = [("yellow", *rng.uniform((350, 10), (450, 230)), rng.uniform(4, 8)) for _ in range(40)]
        flights = [(100, 187, 68), (300, 250, 74), (500, 200, 66)]
        for often in (0.2, 0.7):
            seen = self.seen(flights, extra=lambda k: [
                (c, x + rng.normal(0, 0.4), y + rng.normal(0, 0.4), w) for c, x, y, w in spots if rng.random() < often])
            self.check(seen, flights, 0.25)

    def test_nothing_thrown_means_look_everywhere(self):
        self.assertEqual(flying_parts([[]] * 800, 4800), [[0, 4800]])

    def test_120_fps(self):
        flights = [(100, 187, 60), (300, 240, 66)]
        self.check(self.seen(flights, fps=120), flights, 0.2, fps=120)


class BounceTest(unittest.TestCase):
    @staticmethod
    def ball(first_frame, x, y, vx, vy, frames):
        """A 42 px ball at 240 fps played back at 30. x, y in inches, y up."""
        around = [(21 * math.cos(a), 21 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 40, endpoint=False)]
        t = Track("yellow", diam=42)
        for i in range(frames):
            s = i / 240
            c = (100 + (x + vx * s) * 15, 900 - (y + vy * s - G / 2 * s * s) * 15)
            t.frames.append(first_frame + i)
            t.pts.append(c)
            t.hulls.append(np.array(around) + c)
        return t

    @staticmethod
    def join(first, *rest):
        """The same ball followed through several pieces of its path, with a little noise, most in the first piece."""
        noise = [0.3] * len(first.pts) + [0.1] * sum(len(t.pts) for t in rest)
        for t in rest:
            first.frames += t.frames
            first.pts += t.pts
            first.hulls += t.hulls
        jitter = np.random.default_rng(1).normal(0, 1, (len(first.pts), 2))
        first.pts = [tuple(p + n * j) for p, n, j in zip(first.pts, noise, jitter)]
        return first

    def count(self, *tracks):
        shots, info = measure(list(tracks), np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual(info["fps"], 240)
        return len(shots), info["bounces"]

    def test_bounce_is_not_a_shot(self):
        shot = self.ball(0, 0, 20, 68, 186, 250)                 # lands about 71 in away
        self.assertEqual(self.count(shot), (1, 0))
        self.assertEqual(self.count(shot, self.ball(262, 74, 2, 25, 82, 90)), (1, 1))

    def test_ball_that_left_the_picture_before_bouncing(self):
        # goes out of the top still rising, comes back almost a second later, lands and bounces
        up = self.ball(0, 0, 40, 40, 190, 25)
        back = self.join(self.ball(213, 36, 40, 40, -100, 48), self.ball(261, 44, 12, 10, 85, 120))
        self.assertEqual(self.count(up, back), (1, 1))

    def test_ball_that_starts_far_from_the_shots_is_left_out(self):
        tracks = [self.ball(200 * i, 0, 20, 68, 186, 150) for i in range(5)] + [self.ball(1100, 40, 20, 90, 150, 120)]
        shots, info = measure(tracks, np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual((len(shots), info["elsewhere"]), (5, 1))
        # with only a few shots there's no telling which one is wrong
        shots, info = measure(tracks[3:], np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual((len(shots), info["elsewhere"]), (3, 0))

    def test_shot_and_bounces_followed_as_one_ball(self):
        whole = self.join(self.ball(0, 0, 20, 68, 186, 250), self.ball(250, 71, 2, 25, 120, 148),
                          self.ball(398, 86, 2, 15, 70, 86))
        self.assertEqual(self.count(whole)[0], 1)
        shots, _ = measure([whole], np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertAlmostEqual(shots[0]["speed"], math.hypot(68, 186), delta=3)

    def test_swinging_the_arm_back_is_not_a_bounce(self):
        swing = self.ball(0, 0, 0, 0, 0, 40)
        swing.pts = [(100, 700 + 100 * math.sin(math.pi * i / 40)) for i in range(40)]
        throw = self.ball(40, 0, 13, 68, 186, 200)
        self.assertEqual(self.count(self.join(swing, throw)), (1, 0))

    def test_quick_second_shot_still_counts(self):
        shot = self.ball(0, 0, 20, 68, 186, 250)
        self.assertEqual(self.count(shot, self.ball(262, 0, 20, 68, 186, 200)), (2, 0))
        self.assertEqual(self.count(shot, self.ball(120, 0, 20, 68, 186, 200)), (2, 0))

    def test_which_frame_a_ball_shows_up_in_does_not_change_its_speed(self):
        flights = [self.ball(240 * i, 0, 0, 68, 186, 120) for i in range(5)]
        for t, late in zip(flights, (0, 1, 2, 3, 4)):
            del t.frames[:late], t.pts[:late], t.hulls[:late]
        shots, _ = measure(flights, np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertLess(np.ptp([s["speed"] for s in shots]), 0.1)  # gravity takes 1.5 in/s per frame
        self.assertLess(np.ptp([s["angle"] for s in shots]), 0.02)

    def test_a_shot_seen_partway_is_worked_out_back_to_the_start(self):
        """In a burst the tracker can lose one ball behind another until it's well on its way."""
        flights = [self.ball(240 * i, 0, 0, 68, 186, 80) for i in range(5)]
        del flights[2].frames[:35], flights[2].pts[:35], flights[2].hulls[:35]
        shots, info = measure(flights, np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertAlmostEqual(shots[2]["speed"], math.hypot(68, 186), delta=1.5)
        self.assertAlmostEqual(shots[2]["angle"], shots[1]["angle"], delta=0.5)
        self.assertAlmostEqual(shots[2]["video_t"], 2, delta=0.01)
        self.assertEqual([s["late"] for s in shots], [False, False, True, False, False])

    def test_a_slow_ball_further_away_is_not_a_shot(self):
        hand = self.ball(700, 40, 0, 10, 105, 30)
        hand.hulls = [c + 0.75 * (h - c) for h, c in zip(hand.hulls, hand.pts)]
        shots, info = measure([self.ball(240 * i, 0, 0, 68, 220, 100) for i in range(3)] + [hand],
                              np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual((len(shots), info["slow"]), (3, 1))

    def test_flight_split_in_two_is_one_shot(self):
        """The tracker loses the ball for 0.05 s, 0.1 s after it leaves."""
        s = 36 / 240
        first = self.ball(0, 0, 0, 68, 186, 24)
        second = self.ball(36, 68 * s, 186 * s - G / 2 * s * s, 68, 186 - G * s, 90)
        shots, _ = measure([first, second], np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual(len(shots), 1)
        self.assertAlmostEqual(shots[0]["speed"], math.hypot(68, 186), delta=1)
        self.assertEqual(shots[0]["frames"], 114)

    def test_rapid_fire_is_not_joined(self):
        # every ball is only seen for a moment, and the next one leaves right after that
        self.assertEqual(self.count(*(self.ball(24 * i, 0, 0, 68, 186, 20) for i in range(4))), (4, 0))

    def test_reflection_is_left_out(self):
        mirror = self.ball(300, 50, 20, 34, 90, 100)
        mirror.hulls = [c + (h - c) / 2 for h, c in zip(mirror.hulls, mirror.pts)]
        shots, info = measure([self.ball(0, 0, 0, 68, 186, 120), self.ball(240, 0, 0, 68, 186, 120), mirror],
                              np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual((len(shots), info["small"]), (2, 1))


class TiltedPhoneTest(unittest.TestCase):
    """Two real hand throws. The phone was tilted up, which bends the path away from a plain parabola."""
    # frame, x, y at 240 fps, every 8th frame
    THROWS = [[
        (130, 776.2, 495.8), (138, 738.3, 452.9), (146, 701.2, 412.8), (154, 665.5, 378.7), (162, 630.5, 349.5),
        (170, 595.9, 324.2), (178, 561.8, 303.4), (186, 526.7, 284.3), (194, 492.0, 272.5), (202, 456.6, 262.7),
        (210, 420.6, 256.9), (218, 384.6, 254.7), (226, 347.2, 256.2), (234, 309.3, 262.8), (242, 270.1, 272.3),
        (250, 229.3, 286.8), (258, 187.3, 305.9), (266, 143.7, 330.8), (274, 98.3, 360.6), (282, 49.6, 396.8),
    ], [
        (370, 757.3, 478.9), (378, 719.1, 437.5), (386, 681.9, 400.8), (394, 646.6, 370.3), (402, 613.1, 345.6),
        (410, 579.9, 325.4), (418, 548.0, 309.7), (426, 516.8, 298.9), (434, 485.0, 291.3), (442, 453.5, 286.9),
        (450, 422.7, 287.9), (458, 391.7, 293.0), (466, 360.9, 301.7), (474, 329.2, 313.8), (482, 297.8, 329.9),
        (490, 265.4, 350.0), (498, 232.1, 374.8), (506, 198.6, 403.3), (514, 165.5, 436.6), (522, 129.9, 472.8),
        (530, 92.2, 516.5), (538, 55.4, 563.7),
    ]]

    @staticmethod
    def track(points, diam=29):
        """Fills in the frames between the known ones."""
        known, t = np.array(points), Track("yellow", diam=diam)
        around = [(diam / 2 * math.cos(a), diam / 2 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 40)]
        for frame in range(int(known[0, 0]), int(known[-1, 0]) + 1):
            near = known[np.argsort(abs(known[:, 0] - frame), kind="stable")[:4]]
            c = tuple(np.polyval(np.polyfit(near[:, 0] - frame, near[:, k], 2), 0) for k in (1, 2))
            t.frames.append(frame)
            t.pts.append(c)
            t.hulls.append(np.array(around) + c)
        return t

    def carried(self, first_frame):
        """A ball carried back in the hand: slow, and it doesn't fall like a thrown one."""
        px = 29 / 2.8
        return self.track([(first_frame + i, 200 + 64 * px * i / 240, 500 - (33 * i / 240 - 109 * (i / 240) ** 2) * px)
                           for i in range(0, 65, 8)])

    def test_long_throws_are_found(self):
        for points in self.THROWS:
            shots, info = measure([self.track(points)], np.arange(1600) / 30, Settings(yellow_in=2.8))
            self.assertEqual((len(shots), info["fps"]), (1, 240))
            self.assertGreater(shots[0]["frames"], 140)

    def test_carried_ball_is_not_a_shot(self):
        for points in self.THROWS:
            shots, info = measure([self.track(points), self.carried(1100)], np.arange(1600) / 30,
                                  Settings(yellow_in=2.8))
            self.assertEqual((len(shots), info["slow"], info["fps"]), (1, 1, 240))
            self.assertLess(shots[0]["path"][-1][0], 100)  # the throw, not the carried ball

    def test_slower_shot_still_counts(self):
        hard, soft = BounceTest.ball(0, 0, 20, 90, 220, 200), BounceTest.ball(400, 0, 20, 60, 140, 150)
        shots, info = measure([hard, soft], np.arange(1600) / 30, Settings(yellow_in=2.8))
        self.assertEqual((len(shots), info["slow"]), (2, 0))


class VideoTest(unittest.TestCase):
    def test_browser_can_skip_around_in_a_video(self):
        video = bytes(range(256)) * 10
        with tempfile.TemporaryDirectory() as folder:
            file = Path(folder) / "video.mp4"
            file.write_bytes(video)
            shotlab.jobs["1"] = dict(id="1", path=str(file), video=True)
            server = shotlab.ThreadingHTTPServer(("127.0.0.1", 0), shotlab.Handler)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            self.addCleanup(shotlab.jobs.clear)
            self.addCleanup(server.server_close)
            self.addCleanup(server.shutdown)

            def get(asked=None):
                r = urllib.request.Request(f"http://127.0.0.1:{server.server_port}/result/1/video.mp4",
                                           headers={"Range": asked} if asked else {})
                with urllib.request.urlopen(r, timeout=5) as answer:
                    return answer.status, answer.read()

            self.assertEqual(get(), (200, video))
            self.assertEqual(get("bytes=100-199"), (206, video[100:200]))
            self.assertEqual(get("bytes=2000-"), (206, video[2000:]))
            self.assertEqual(get("bytes=-50"), (206, video[-50:]))
            with self.assertRaises(urllib.error.HTTPError) as past_the_end:
                get("bytes=99999-")
            self.assertEqual(past_the_end.exception.code, 416)
            past_the_end.exception.close()


THROW_DRAG = 0.0013  # 1/in, estimate for a 2.8 in ball with holes


def landing(speed, angle_deg, height):
    """How far out the ball comes back down through this height, inches. None if it never gets that high."""
    vx, vy = speed * math.cos(math.radians(angle_deg)), speed * math.sin(math.radians(angle_deg))
    x, y, dt = 0.0, 0.0, 0.001
    while vy > 0 or y > height:
        v = math.hypot(vx, vy)
        vx, vy = vx - THROW_DRAG * v * vx * dt, vy - (G + THROW_DRAG * v * vy) * dt
        if vy <= 0 and y < height:
            return None
        x, y = x + vx * dt, y + vy * dt
    return x


class RealThrowsTest(unittest.TestCase):
    """Three hand throws filmed at 240 fps (played back at 30) with a 2.8 in ball. Distance from the wall to the
    first bounce was measured with a tape. Only the ball's tracked outline is saved, not the video."""

    def test_landing_matches_the_tape_measure(self):
        throws = json.loads((Path(__file__).parent / "real_throws.json").read_text())
        for throw in throws:
            hulls = [np.array(h, float) for h in throw["hulls"]]
            track = Track("yellow", throw["frames"], [tuple(p) for p in throw["pts"]], hulls, 43)
            shots, info = measure([track], np.arange(throw["frames"][-1] + 1) / 30, Settings(yellow_in=2.8))
            self.assertEqual(info["fps"], 240)
            shot, (x, y) = shots[0], shots[0]["path"][0]
            inch = 2.8 / shot["width_px"]
            drop = (throw["floor_px"] - y) * inch - 1.4
            distance = landing(shot["speed"], shot["angle"], -drop) + (throw["wall_px"] - x) * inch
            print(f"tape {throw['measured_in']} in, shot lab {distance:.0f} in, gravity {info['gravity']:.0f}")
            self.assertAlmostEqual(distance / throw["measured_in"], 1, delta=0.15)


if __name__ == "__main__":
    unittest.main()
