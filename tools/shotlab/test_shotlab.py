"""Fake slow-mo video + fake robot log with known answers. Run: python -m unittest (from this folder)"""
import json
import math
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

import cv2
import numpy as np

import shotlab
from analyze import G, Settings, Track, analyze, find_dips, landing, measure, read_log, sync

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
        self.assertAlmostEqual(self.result["groups"][0]["speed_sd"], np.std(SPEEDS, ddof=1), delta=1)

    def test_finds_slow_motion_rate(self):
        self.assertEqual(self.result["info"]["fps"], 240)

    def test_matches_robot_log(self):
        for shot, fly in zip(self.result["shots"], FLYWHEEL):
            self.assertAlmostEqual(shot["robot"]["velocity"], fly, delta=6)

    def test_wrong_log_is_not_matched(self):
        log, _ = read_log(make_log())
        dips = [d for d in find_dips(log) if d["t"] < 4 or d["t"] > 15]
        self.assertEqual(sync(self.result["shots"], dips)[0], {})

    def test_even_shots_need_the_clock(self):
        shots = [dict(video_t=float(t)) for t in range(0, 20, 5)]
        dips = [dict(t=float(t)) for t in range(3, 60, 5)]
        self.assertEqual(sync(shots, dips)[0], {})
        self.assertEqual(sync(shots, dips, clock_offset=13.5)[0], {0: 2, 1: 3, 2: 4, 3: 5})


    def test_another_run_is_not_matched(self):
        rng = np.random.default_rng(0)
        near = far = unknown = 0
        for _ in range(100):
            shots = [dict(video_t=float(t)) for t in np.cumsum(rng.uniform(0.5, 2.5, 5))]
            other = [dict(t=float(t)) for t in 5 + np.cumsum(rng.uniform(0.5, 6, 25))]
            far += bool(sync(shots, other, clock_offset=600)[0])
            unknown += bool(sync(shots, other)[0])
            right = [dict(t=s["video_t"] + 40) for s in shots]
            near += len(sync(shots, right, clock_offset=45)[0]) == 5
        self.assertEqual((near, far), (100, 0))
        self.assertLess(unknown, 10)  # no clock to go by, so luck can't be ruled out completely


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
        """The same ball followed through several pieces of its path, with a little measuring noise, most in the first piece."""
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
