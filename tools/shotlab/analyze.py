"""Slow-mo video of shots + the robot's shot log -> how consistent the shooter is.

The camera must be level and square to the ball's path. Small hand shake is cancelled out, a tripod is better.
"""
import csv
import io
import math
import os
import queue
import struct
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field

import cv2
import numpy as np

G = 386.1  # in/s^2
# holey balls have a lot of drag, which pulls down on the way up and makes gravity look a bit bigger
EXPECTED_G = G * 1.1
REAL_FPS = [30, 60, 120, 240, 480, 960]
FIT_SECONDS = 0.2  # only fit the start of the flight, drag bends the path after that (0.4% error at 0.2 s)
MAX_SIDE = 1280
TURRET_DEG_PER_TICK = 360 / (145.1 * 97 / 53)  # the motor turret, up to december 2026
SAME_SIZE, SAME_SPOT = 0.03, 0.02  # how far off the background can be when the phone was in the same spot
BURST = 0.5  # s, balls closer together than this were shot in one go
NOMINAL_VOLTS = 12  # same as Shooter.java
BEFORE = 0.2, 0.04  # s before a shot, where its flywheel speed is read. the ball isn't slowing it yet
BALL_SEEN = 2  # times the noise, how clearly a shot shows up in the robot log
TOO_CLOSE = 3.5  # two ways to line up the shots that differ less than this can't be told apart
SHORT_FLIGHT = 0.12  # seconds. less than this is too little of the path to trust the speed
MIN_BALL_PX = 10
LOOK_EVERY = 6  # frames. the first look through the video only checks this many, a flight is dozens of frames long
AROUND = 12  # frames before and after a ball was seen that get measured too
CLOCKS_AGREE = 30  # s, how far apart the phone's, computer's and robot's idea of when the shots were can be
EDGE = 5  # px. balls this close to the edge are probably cut off

# HSV ranges (hue is 0-180 in opencv)
COLORS = {
    "yellow": ((17, 80, 80), (40, 255, 255)),
    "blue": ((98, 90, 50), (130, 255, 255)),
}


class ShotError(Exception):
    """Something the person can fix. The message is shown on the page."""


@dataclass
class Settings:
    yellow_in: float = 2.8      # ball diameters, inches
    blue_in: float = 3.6  # a nectar, from the game manual
    real_fps: float = 0         # 0 = work it out from gravity


@dataclass
class Track:
    color: str
    frames: list = field(default_factory=list)
    pts: list = field(default_factory=list)    # (x, y) px
    hulls: list = field(default_factory=list)
    diam: float = 0
    vel: tuple = None
    missed: int = 0


# ---------------------------------------------------------------- video

def open_video(path):
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise ShotError("Couldn't open that video. Send the original file from the phone's gallery.")
    return cap


def frame_count(path):
    cap = open_video(path)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    return n


def each_frame(path, work, parts, times=None):
    """Runs work(frame number, frame) on several frames at a time. Yields (frame number, time in the video, result)
    in order. Frames that aren't worked on have None as the result.

    parts: (start, end, step) of the frames to work on, end None = the end of the video.
    times: when each frame is, if that's known already. Then it can jump ahead between the parts.
    """
    workers = max(os.cpu_count() or 1, 2)
    waiting = queue.Queue(2 * workers)  # reading stops while this is full, so a long video doesn't fill the memory
    stopped = threading.Event()

    def read(pool):
        cap, at = open_video(path), 0  # at: the next frame it would read
        try:
            for start, end, step in parts:
                ready = False
                if times is not None and start - at > 60:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, round(times[start] * cap.get(cv2.CAP_PROP_FPS)) - 5)
                    # don't trust where it says it is, find the frame by its time
                    landed = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000 if cap.grab() else math.inf
                    near = int(np.argmin(abs(times - landed))) if landed < math.inf else 0
                    if at <= near <= start and abs(times[near] - landed) < 0.002:
                        at, ready = near, True
                    else:
                        cap.release()
                        cap, at = open_video(path), 0
                while (end is None or at < end) and not stopped.is_set():
                    if not ready and not cap.grab():
                        break
                    ready = False
                    when = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000  # only right after the grab
                    if at >= start:
                        job = None
                        if (at - start) % step == 0:
                            ok, frame = cap.retrieve()
                            if not ok:
                                break
                            job = pool.submit(work, at, frame)
                        waiting.put((at, when, job))
                    at += 1
            waiting.put(None)
        except Exception as e:
            waiting.put(e)
        finally:
            cap.release()

    with ThreadPoolExecutor(workers) as pool:
        reader = threading.Thread(target=read, args=(pool,), daemon=True)
        reader.start()
        item = None
        try:
            while isinstance(item := waiting.get(), tuple):
                yield item[0], item[1], item[2] and item[2].result()
            if item is not None:
                raise item
        finally:
            stopped.set()
            while isinstance(item, tuple):  # something went wrong, so let the reader finish
                item = waiting.get()
            reader.join()


def shrink(frame):
    s = MAX_SIDE / max(frame.shape[:2])
    # INTER_AREA is 5 times slower, and only needed when several pixels turn into one
    how = cv2.INTER_LINEAR if s > 0.5 else cv2.INTER_AREA
    return frame if s >= 1 else cv2.resize(frame, None, fx=s, fy=s, interpolation=how)


class Steady:
    """Follows the still parts of the scene to undo hand shake. Everything is lined up with the first frame."""

    def __init__(self, small):
        self.ref = small
        self.pts = cv2.goodFeaturesToTrack(self.ref, 300, 0.01, 8)

    @staticmethod
    def small(frame):
        return cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)

    def follow(self, small, guess):
        """How the camera moved from the first frame to this one, as a 2x3 matrix. None if it can't tell.

        small: this frame, from small(). guess: how it moved around then."""
        half = guess.copy()
        half[:, 2] /= 2
        start = cv2.transform(self.pts, half).astype(np.float32)
        now, ok, _ = cv2.calcOpticalFlowPyrLK(self.ref, small, self.pts, start, None, winSize=(15, 15), maxLevel=2,
                                              flags=cv2.OPTFLOW_USE_INITIAL_FLOW)
        ok = ok.ravel() > 0
        if ok.sum() < 12:
            return None
        found, used = cv2.estimateAffinePartial2D(self.pts[ok], now[ok], ransacReprojThreshold=1.0)
        # people and balls move too, so only believe it if a good part of the scene agrees
        if found is None or used.sum() < max(12, 0.25 * len(self.pts)):
            return None
        found[:, 2] *= 2
        return found


@dataclass
class Scene:
    """What the first look through the video found."""
    still: np.ndarray   # the scene without the flying balls
    moves: list | None  # how the camera moved in every frame, None if it was still
    steady: Steady
    times: np.ndarray   # when every frame is, in the video's own seconds
    parts: list         # (start, end) frames with a ball that moves


def first_look(path, progress):
    """Checks a few frames per ball flight, to learn what the scene looks like and where to look closer."""
    total = max(frame_count(path), 1)
    times, small_frames = [], []
    keep = {int(k) // LOOK_EVERY * LOOK_EVERY for k in np.linspace(0, total - 1, 25)}
    frames, coarse, move, lost = {}, [], np.eye(2, 3), 0

    def prepare(i, frame):
        frame = shrink(frame)
        half = cv2.resize(frame, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        # as a jpeg, or a long video fills the memory
        return Steady.small(frame), cv2.imencode(".jpg", half, (cv2.IMWRITE_JPEG_QUALITY, 92))[1], \
            frame if i in keep else None

    steady = None
    for i, when, result in each_frame(path, prepare, [(0, None, LOOK_EVERY)]):
        times.append(when)
        if result is None:
            continue
        small, jpeg, frame = result
        steady = steady or Steady(small)
        # with nothing to hold on to, trust the tripod
        if steady.pts is not None and len(steady.pts) >= 12:
            found = steady.follow(small, move)
            lost += found is None
            move = move if found is None else found
        coarse.append(move)
        small_frames.append(jpeg)
        if frame is not None:
            frames[i // LOOK_EVERY] = frame
        progress(min(1, len(times) / total))
    if len(times) < 10:
        raise ShotError("That video is too short or couldn't be read.")

    shake = max(np.abs(m[:, 2]).max() for m in coarse)
    if lost > 0.3 * len(coarse):
        # couldn't follow the scene. that's fine if it never moved, like a plain wall from a tripod
        still = middle(list(frames.values()))
        if np.median([(cv2.absdiff(f, still).max(axis=2) > 40).mean() for f in frames.values()]) > 0.05:
            raise ShotError("The camera moved too much. Prop the phone up so it can't shift, then film again.")
        shake = 0
    if shake < 0.7:
        coarse = None
    still = middle([level(f, coarse[k]) if coarse else f for k, f in frames.items()])

    times = np.array(times)
    if len(times) < 2 or np.any(np.diff(times) <= 0):  # no usable timestamps, assume even spacing
        times = np.arange(len(times)) / 30.0
    moves = None
    if coarse:
        at = np.arange(len(coarse)) * LOOK_EVERY
        flat = np.array(coarse).reshape(-1, 6)
        moves = list(np.column_stack([np.interp(np.arange(len(times)), at, v) for v in flat.T]).reshape(-1, 2, 3))

    small_still = cv2.resize(still, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)

    def look(k):
        half, move = cv2.imdecode(small_frames[k], cv2.IMREAD_COLOR), None
        if coarse:
            move = coarse[k].copy()
            move[:, 2] /= 2
            half = level(half, move)
        return find_balls(half, small_still, move, MIN_BALL_PX * 0.4)

    with ThreadPoolExecutor(max(os.cpu_count() or 1, 2)) as pool:
        seen = list(pool.map(look, range(len(small_frames))))
    return Scene(still, moves, steady, times, flying_parts(seen, len(times)))


def flying_parts(seen, total):
    """(start, end) frames around every ball that moves like a thrown one: about the same speed from one look to the
    next, bent down by gravity. That skips specks and balls held in a hand. seen: the balls in every LOOK_EVERYth frame.
    """
    def follows(a, b, c, step):
        """Whether c is where a ball that went from a to b in one look would be, "step" looks after b."""
        if not a[0] == b[0] == c[0] or max(b[3], c[3]) > 1.6 * min(b[3], c[3]):
            return False
        off_x, off_y = c[1] - b[1] - step * (b[1] - a[1]), c[2] - b[2] - step * (b[2] - a[2])
        fall = step * (step + 1) / 2  # how much more gravity bends the path when a look was missed
        # in 1/40 s gravity adds 0.1 ball widths, but in 1/20 s (120 fps) it's 0.4 and in 1/10 s 1.4
        return abs(off_x) < 0.4 * fall * b[3] and -0.4 * fall * b[3] < off_y < 1.7 * fall * b[3]

    # something that's often in the same spot isn't flying. these are the looks something was in each 2 px square
    there = {}
    for k, balls in enumerate(seen):
        for b in balls:
            there.setdefault((b[0], b[1] // 2, b[2] // 2), set()).add(k)

    def stays(b):
        near = [there.get((b[0], b[1] // 2 + i, b[2] // 2 + j), ()) for i in (-1, 0, 1) for j in (-1, 0, 1)]
        return len(set().union(*near)) > max(0.1 * len(seen), 8)

    seen = [[b for b in balls if not stays(b)] for balls in seen]

    # start, end: looks. first, before, last: the ball then. far: ball widths per look. away: distance from first
    flying, done = [], []
    for k, balls in enumerate(seen):
        going, taken = [], []
        for f in flying:
            step = k - f["end"]
            ball = next((b for b in balls if follows(f["before"], f["last"], b, step)), None)
            if ball is None:
                (going if step < 2 else done).append(f)
                continue
            taken.append(ball)
            # where it would have been one look ago, if that one was missed
            near = [b - (b - a) / step for a, b in zip(f["last"][1:3], ball[1:3])]
            far = math.hypot(ball[1] - near[0], ball[2] - near[1]) / ball[3]
            going.append(dict(f, end=k, before=(ball[0], *near, ball[3]), last=ball, looks=f["looks"] + 1,
                              far=max(f["far"], far),
                              away=max(f["away"], math.dist(f["first"][1:3], ball[1:3]))))
        for b in balls:
            if any(b is t for t in taken):
                continue
            for a in seen[k - 1] if k else []:
                if a[0] == b[0] and max(a[3], b[3]) < 1.6 * min(a[3], b[3]) and \
                        a[3] * 0.2 < math.hypot(b[1] - a[1], b[2] - a[2]) < 8 * a[3]:
                    going.append(dict(start=k - 1, end=k, first=a, before=a, last=b, looks=2, far=0, away=0))
        flying = going

    flights = [f for f in done + flying if f["looks"] >= 4 and f["far"] > 0.75]
    if flights:
        # specks can line up like a flight too, but they're a lot smaller than the ball that goes the furthest
        furthest = max(f["away"] for f in flights)
        ball = np.median([f["last"][3] for f in flights if f["away"] > 0.5 * furthest])
        flights = [f for f in flights if f["last"][3] > 0.5 * ball and f["away"] > 2 * ball]

    parts = []
    for f in sorted(flights, key=lambda f: f["start"]):
        start, end = max(f["start"] * LOOK_EVERY - AROUND, 0), min(f["end"] * LOOK_EVERY + AROUND + 1, total)
        if parts and start - parts[-1][1] < 2 * AROUND:
            parts[-1][1] = max(end, parts[-1][1])
        else:
            parts.append([start, end])
    return parts or [[0, total]]  # maybe it was filmed at 30 fps, too few pictures of each shot to be picky


def middle(frames):
    """The median of each pixel. A lot faster than np.median, which turns everything into floats."""
    frames = np.stack(frames)
    return np.partition(frames, len(frames) // 2, axis=0)[len(frames) // 2]


def level(frame, move):
    """Shift a frame back so it lines up with the first one."""
    return cv2.warpAffine(frame, move, (frame.shape[1], frame.shape[0]), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)


def sharpen(contour, diff):
    """Move the ball's edge to where the picture is halfway to the background.

    Video stores color at half resolution, so the color mask bleeds past the real edge and the ball looks
    too big, which would make every speed read low.
    """
    x, y, w, h = cv2.boundingRect(contour)
    inside = np.zeros((h, w), np.uint8)
    cv2.drawContours(inside, [contour - [x, y]], -1, 255, -1)
    patch = diff[y:y + h, x:x + w]
    level = np.percentile(patch[inside > 0], 70) / 2
    if level < 10:  # ball looks like what's behind it, color is all there is
        return contour
    pts = cv2.findNonZero(((patch > level) & (inside > 0)).astype(np.uint8))
    return contour if pts is None else pts + [x, y]


def find_balls(frame, bg, move=None, smallest=MIN_BALL_PX):
    diff = cv2.absdiff(frame, bg)
    # the strongest of the 3 channels. yellow on a white wall is just as bright, but its blue is way off
    diff = cv2.max(cv2.max(diff[..., 0], diff[..., 1]), diff[..., 2])
    moving = cv2.threshold(diff, 30, 255, cv2.THRESH_BINARY)[1]
    if cv2.countNonZero(moving) < 30:
        return []
    h, w = moving.shape
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    found = []
    for color, (lo, hi) in COLORS.items():
        mask = cv2.bitwise_and(cv2.inRange(hsv, lo, hi), moving)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        for c in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
            if cv2.contourArea(cv2.convexHull(c)) < smallest ** 2 * 0.7:
                continue  # sharpening only makes it smaller
            hull = cv2.convexHull(sharpen(c, diff))
            area = cv2.contourArea(hull)
            if area < smallest ** 2 * 0.7 or cv2.contourArea(c) < 0.6 * area or area < 0.3 * cv2.contourArea(c):
                continue
            edge = hull if move is None else cv2.transform(hull.astype(np.float64), move).astype(np.float32)
            x, y, bw, bh = cv2.boundingRect(edge)
            if x <= EDGE or y <= EDGE or x + bw >= w - EDGE or y + bh >= h - EDGE:
                continue  # cut off by the edge, its center would be wrong
            (_, (a, b), _) = cv2.minAreaRect(hull)
            if max(a, b) > 2.5 * max(min(a, b), 1):
                continue
            m = cv2.moments(hull)
            found.append((color, m["m10"] / m["m00"], m["m01"] / m["m00"], min(a, b) + 1,
                          hull.reshape(-1, 2).astype(float)))
    return found


def track_balls(path, scene, progress):
    """Follows every ball through the parts of the video where one moves."""
    active, done, last, count = [], [], -1, 0
    total = sum(end - start for start, end in scene.parts)

    def look(i, frame):
        frame, move = shrink(frame), None
        if scene.moves:
            move = scene.steady.follow(Steady.small(frame), scene.moves[i])
            move = scene.moves[i] if move is None else move
            frame = level(frame, move)
        return find_balls(frame, scene.still, move), move

    for i, _, (balls, move) in each_frame(path, look, [(a, b, 1) for a, b in scene.parts], scene.times):
        if move is not None:
            scene.moves[i] = move
        if i != last + 1:
            done, active = done + active, []
        last = i
        pairs = []
        for ti, t in enumerate(active):
            gap = i - t.frames[-1]
            px, py = t.pts[-1]
            if t.vel:
                px, py = px + t.vel[0] * gap, py + t.vel[1] * gap
                gate = 0.6 * t.diam + 0.4 * math.hypot(*t.vel) * gap
            else:
                gate = 3 * t.diam
            for bi, b in enumerate(balls):
                d = math.hypot(b[1] - px, b[2] - py)
                if b[0] == t.color and d < gate and 0.5 < b[3] / t.diam < 2:
                    pairs.append((d, ti, bi))
        used_t, used_b = set(), set()
        for d, ti, bi in sorted(pairs):
            if ti in used_t or bi in used_b:
                continue
            used_t.add(ti)
            used_b.add(bi)
            t, b = active[ti], balls[bi]
            gap = i - t.frames[-1]
            t.vel = ((b[1] - t.pts[-1][0]) / gap, (b[2] - t.pts[-1][1]) / gap)
            t.frames.append(i)
            t.pts.append((b[1], b[2]))
            t.hulls.append(b[4])
            t.diam = 0.8 * t.diam + 0.2 * b[3]
            t.missed = 0
        keep = []
        for ti, t in enumerate(active):
            if ti not in used_t:
                t.missed += 1
            (keep if t.missed <= 3 else done).append(t)
        for bi, b in enumerate(balls):
            if bi not in used_b:
                keep.append(Track(b[0], [i], [(b[1], b[2])], [b[4]], b[3]))
        active = keep
        count += 1
        progress(count / total)
    return done + active


# ---------------------------------------------------------------- physics

def poly(t, v):
    """Quadratic fit. Returns coefficients (a, b, c), rms residual, covariance."""
    A = np.column_stack([t * t, t, np.ones_like(t)])
    c, *_ = np.linalg.lstsq(A, v, rcond=None)
    res = v - A @ c
    var = (res @ res) / max(len(t) - 3, 1)
    return c, math.sqrt(np.mean(res ** 2)), var * np.linalg.pinv(A.T @ A)


def free_flight(track, times, stop=None):
    """The part of the track (before index stop) where the ball is flying free, as indexes (start, end).
    None if it isn't a shot.

    Finds a piece that is clearly a parabola, then grows it both ways until the ball stops following it. Going
    backwards that is the hand or shooter letting go, going forwards it's the ball hitting something.
    """
    n = len(track.pts) if stop is None else stop
    if n < 8 or track.diam < MIN_BALL_PX:
        return None
    p, t = np.array(track.pts[:n]), times[track.frames[:n]]
    limit = max(0.05 * track.diam, 0.7)

    def fit(s, e):
        tt = t[s:e] - t[s]
        cx, rx, _ = poly(tt, p[s:e, 0])
        cy, ry, _ = poly(tt, p[s:e, 1])
        return cx, cy, math.hypot(rx, ry)

    def travelled(s, e):
        return np.hypot(*(p[s:e] - p[s]).T).max()

    def misses(s, e, i):
        cx, cy, _ = fit(s, e)
        at = t[i] - t[s]
        return math.hypot(np.polyval(cx, at) - p[i, 0], np.polyval(cy, at) - p[i, 1])

    # a ball waiting in a hand can be in the track for ages, so only look where it's moving at speed
    size = min(max(8, n // 8), 24)
    fast = [travelled(s, s + size) / (t[s + size - 1] - t[s]) for s in range(n - size + 1)]
    best = None
    for s in np.flatnonzero(np.array(fast) > 0.4 * max(fast)):
        s = int(s)
        cx, cy, off = fit(s, s + size)
        if off < limit and cy[0] > 0 and travelled(s, s + size) > 0.5 * track.diam:
            if best is None or off < best[0]:
                best = (off, s)
    if best is None:
        return None

    s, e = best[1], best[1] + size
    # up to 2 bad frames in a row are noise, a 3rd means the flight ended there
    for step in (1, -1):
        bad = 0
        while bad < 3:
            i = e + bad if step == 1 else s - 1 - bad
            if not 0 <= i < n:
                break
            near = (max(s, e - 40), e) if step == 1 else (s, min(e, s + 40))
            if misses(*near, i) > 0.12 * track.diam:
                bad += 1
                continue
            if step == 1:
                e = i + 1
            else:
                s = i
            bad = 0
    cx, cy, off = fit(s, e)
    path = travelled(s, e)
    # a phone tilted up 20 degrees sees a long flight up to 0.9% of its length away from a plain parabola
    if cy[1] >= 0 or cy[0] <= 0 or off > max(2 * limit, 0.01 * path) or path < 3 * track.diam:
        return None  # not going up, not falling, or didn't go anywhere
    return s, e


def fell_first(track, s, e, times):
    """True if the ball was falling right before this flight, so the flight is a bounce and not a shot."""
    p, t = np.array(track.pts), times[track.frames]
    j = min(e, s + 40)
    out = poly(t[s:j] - t[s], p[s:j, 1])[0]
    best = None
    for end in range(s + 1, s - 6, -1):  # the frames where it touches the floor fit neither flight
        i = end - 12
        if i < 0:
            break
        tt = t[i:end] - t[end - 1]
        cy, off, _ = poly(tt, p[i:end, 1])
        off = math.hypot(off, poly(tt, p[i:end, 0])[1])
        if best is None or off < best[0]:
            best = (off, cy)
    if best is None or best[0] > max(0.05 * track.diam, 0.7):
        return False
    down, up = best[1][1], -out[1]
    # a hand swinging back before a throw also goes down first, but the throw is faster than the swing
    return best[1][0] > 0 and down > up


def is_bounce(first, second, times, inch):
    """True if the second flight is the first ball coming back up off the floor, not a new shot."""
    (a, s1, e1), (b, s2, e2) = first, second
    if a.color != b.color:
        return False
    i, j = max(s1, e1 - 40), min(e2, s2 + 40)
    ta, tb = times[a.frames[i:e1]], times[b.frames[s2:j]]
    pa, pb = np.array(a.pts[i:e1]), np.array(b.pts[s2:j])
    cx, cy = poly(ta - ta[-1], pa[:, 0])[0], poly(ta - ta[-1], pa[:, 1])[0]
    up = -poly(tb - tb[0], pb[:, 1])[0][1]
    gap = tb[0] - ta[-1]
    real_gap = gap * math.sqrt(max(2 * cy[0] * inch, 0) / G)  # the video may be slowed down, gravity isn't
    if not 0 <= real_gap < 0.5 or cy[1] <= 0:
        return False  # too long ago, or the first ball wasn't on its way down
    onward = (pb[0, 0] - pa[-1, 0]) * math.copysign(1, cx[1])  # the next shot starts back at the shooter instead
    landed_near = -3 * a.diam < onward < 1.5 * abs(cx[1]) * gap + 3 * a.diam
    low = pb[0, 1] > pa[-1, 1] - 3 * a.diam
    return landed_near and low and up < cy[1] + 2 * cy[0] * gap  # a bounce is never faster than the fall


def start_speed(track, s, e, times):
    """How fast the ball sets off, in px per second of the video."""
    e = min(e, s + 40)
    t, p = times[track.frames[s:e]], np.array(track.pts[s:e])
    return math.hypot(*(poly(t - t[0], p[:, k])[0][1] for k in (0, 1)))


def ball_width(track, s, e):
    """Diameter in px measured across the direction of motion, so motion blur doesn't stretch it."""
    p, widths = np.array(track.pts), []
    for i in range(s, e):
        d = p[min(i + 1, e - 1)] - p[max(i - 1, s)]
        size = math.hypot(*d)
        if size < 1e-6:
            continue
        across = track.hulls[i] @ np.array([-d[1], d[0]]) / size
        # should be + 1 to count both edge pixels, but the half resolution color adds about 1 px back
        widths.append(across.max() - across.min())
    # a bright window behind the ball eats into its edge, so lean towards the bigger readings
    return float(np.percentile(widths, 75))


def join_split(flights, times):
    """Joins the parts of a flight that the tracker lost for a moment, like where the background changes behind it."""
    joined = []
    for t, s, e in sorted(flights, key=lambda f: f[0].frames[f[1]]):
        for k, (t0, s0, e0) in enumerate(joined):
            gap = t.frames[s] - t0.frames[e0 - 1]
            if t0.color != t.color or not 0 < gap < 120:
                continue
            both = Track(t.color, t0.frames[s0:e0] + t.frames[s:e], t0.pts[s0:e0] + t.pts[s:e],
                         t0.hulls[s0:e0] + t.hulls[s:e], (t0.diam + t.diam) / 2)
            # two balls on the same path aren't one flight, the second one is further back than the first would be
            i, j = max(e0 - s0 - 60, 0), e0 - s0 + 60
            tt, p = times[both.frames[i:j]], np.array(both.pts[i:j])
            off = math.hypot(*(poly(tt - tt[0], p[:, k])[1] for k in (0, 1)))
            if off > max(0.1 * both.diam, 1.4, 0.01 * np.hypot(*(p[-1] - p[0]))):
                continue
            joined[k] = (both, 0, len(both.pts))
            break
        else:
            joined.append((t, s, e))
    return joined


def measure(tracks, times, cfg):
    sizes = {"yellow": cfg.yellow_in, "blue": cfg.blue_in}
    flights = []
    bounces = []
    for t in tracks:
        seg = free_flight(t, times)
        while seg and fell_first(t, *seg, times):
            bounces.append((t, *seg, ball_width(t, *seg)))
            seg = free_flight(t, times, stop=seg[0])  # the shot itself may be earlier in the same track
        if seg:
            flights.append((t, *seg))
    flights = [(*f, ball_width(*f)) for f in join_split(flights, times)]
    # a reflection in a window or mirror is further away than the ball, so it looks smaller
    usual = {c: np.percentile([f[3] for f in flights if f[0].color == c], 75) for c in {f[0].color for f in flights}}
    small = int(sum(f[3] < 0.65 * usual[f[0].color] for f in flights))
    flights = [f for f in flights if f[3] >= 0.65 * usual[f[0].color]]
    if not flights:
        raise ShotError("No shots found. The ball has to fly across the frame, be yellow or blue, and be well lit.")
    flights.sort(key=lambda f: times[f[0].frames[f[1]]])
    bounced = [any(is_bounce(f[:3], g[:3], times, sizes[f[0].color] / f[3]) for f in flights[:i])
               for i, g in enumerate(flights)]
    bounces += [f for f, b in zip(flights, bounced) if b]
    flights = [f for f, b in zip(flights, bounced) if not b]

    # a ball carried in the hand can look like a slow shot
    width = {c: np.median([f[3] for f in flights if f[0].color == c]) for c in {f[0].color for f in flights}}
    speeds = [start_speed(*f[:3], times) * sizes[f[0].color] / width[f[0].color] for f in flights]
    slow = int(sum(v < max(speeds) / 2 for v in speeds))
    flights = [f for f, v in zip(flights, speeds) if v >= max(speeds) / 2]

    # every shot is in the same plane, so share one scale per color instead of adding noise to each shot
    scale = {c: sizes[c] / np.median([f[3] for f in flights if f[0].color == c])
             for c in {f[0].color for f in flights}}

    # slow-mo files are often stamped with playback time. gravity tells us how much they were slowed down
    stamped = 1 / np.median(np.diff(times))
    # a bounce shows gravity just as well as a shot, and a long flight shows it much better than a short one
    longest = max(e - s for _, s, e, _ in flights + bounces)
    g_seen = []
    for t, s, e, _ in flights + bounces:
        if e - s < longest / 2 or t.color not in scale:
            continue
        tt = times[t.frames[s:e]]
        c, _, _ = poly(tt - tt[0], np.array(t.pts)[s:e, 1])
        g_seen.append(2 * c[0] * scale[t.color])
    g_seen = float(np.median(g_seen))
    guess = stamped * math.sqrt(EXPECTED_G / g_seen)
    fps = cfg.real_fps or min(REAL_FPS, key=lambda f: abs(math.log(f / guess)))
    real = times * stamped / fps

    fits = []
    for t, s, e, _ in flights:
        tt = real[t.frames[s:e]] - real[t.frames[s]]
        m = max(8, int(np.sum(tt <= FIT_SECONDS)))
        xy = np.array(t.pts)[s:s + m] * scale[t.color]
        fits.append((tt[:m], xy, poly(tt[:m], xy[:, 0]), poly(tt[:m], xy[:, 1])))

    # gravity slows a ball by 1.6 in/s per frame, so read every speed at the same height, not where it was first seen
    exits = {c: np.median([(fx[0][2], fy[0][2]) for (t, *_), (_, _, fx, fy) in zip(flights, fits) if t.color == c],
                          axis=0) for c in scale}
    shots, g_all = [], []
    for (t, s, e, width), (tt, xy, (cx, _, covx), (cy, _, covy)) in zip(flights, fits):
        exit_x, exit_y = exits[t.color]
        early = (exit_y - cy[2]) / cy[1]  # s until it's at that height
        late = False
        if early < -0.03 and len(flights) >= 4:
            # maybe another ball hid the start. then its path leads back to where the others start
            bend = np.median([(fx[0][0], fy[0][0]) for _, _, fx, fy in fits], axis=0)
            (vx, x), (vy, y) = (np.polyfit(tt, xy[:, k] - bend[k] * tt ** 2, 1) for k in (0, 1))
            back = np.roots([bend[1], vy, y - exit_y])
            back = back[np.isreal(back) & (back.real < 0)].real
            if len(back) and back.max() > -0.3 and \
                    abs(np.polyval([bend[0], vx, x], back.max()) - exit_x) < 2 * sizes[t.color]:
                late, early, cx, cy = True, float(back.max()), (bend[0], vx, x), (bend[1], vy, y)
        if not late and abs(early) >= 0.03:
            early = 0  # it started somewhere else, like a hand throw
        vx, vy = abs(cx[1] + 2 * cx[0] * early), -(cy[1] + 2 * cy[0] * early)
        speed = math.hypot(vx, vy)
        noise = math.sqrt((vx / speed) ** 2 * covx[1, 1] + (vy / speed) ** 2 * covy[1, 1])
        angle = math.degrees(math.atan2(vy, vx))
        angle_noise = math.degrees(math.sqrt(vy ** 2 * covx[1, 1] + vx ** 2 * covy[1, 1]) / speed ** 2)
        g_all.append(2 * cy[0])
        shots.append(dict(
            color=t.color, video_t=float(real[t.frames[s]] + (early if late else 0)), speed=speed, angle=angle,
            noise=noise, angle_noise=angle_noise, width_px=width, frames=int(e - s), late=late,
            path=[t.pts[i] for i in range(s, e)], path_frames=t.frames[s:e]))
    # the robot shoots from one place, so a ball that starts far from all the others is something else
    starts = np.array([s["path"][0] for s in shots])
    away = np.hypot(*(starts - np.median(starts, axis=0)).T) / [s["width_px"] for s in shots]
    elsewhere = 0
    if len(shots) >= 5 and np.mean(away < 1.5) >= 0.7:
        kept = [s for s, a in zip(shots, away) if a < 5 or s["late"]]
        elsewhere, shots = len(shots) - len(kept), kept
    shots.sort(key=lambda s: s["video_t"])
    shots = [dict(n=i + 1, **s) for i, s in enumerate(shots)]
    return shots, dict(fps=fps, file_fps=float(stamped), bounces=len(bounces), slow=slow, small=small,
                       elsewhere=elsewhere, gravity=float(np.median(g_all)), duration=float(real[-1] - real[0]))


# ---------------------------------------------------------------- robot log

def read_log(text):
    meta, rows = {}, []
    for line in text.splitlines():
        if line.startswith("#"):
            k, _, v = line[1:].strip().partition("=")
            meta[k] = float(v)
        elif line.strip():
            rows.append(line)
    try:
        table = list(csv.DictReader(io.StringIO("\n".join(rows))))
        log = {k: np.array([float(r[k]) for r in table]) for k in
               ("t", "target", "velocity", "battery", "hood", "distance", "shooting")}
    except (KeyError, TypeError, ValueError):
        raise ShotError("That isn't a shot log from the robot.")
    for k in ("power", "turret_deg", "current", "kP"):  # older logs don't have all of these
        log[k] = np.array([float(r.get(k) or "nan") for r in table])
    if table and "turret" in table[0]:  # from the motor turret, in motor ticks
        log["turret_deg"] = np.array([float(r["turret"] or "nan") for r in table]) * TURRET_DEG_PER_TICK
    if "kP" in meta and np.isnan(log["kP"]).all():  # added by hand to an older log, when it's known what it was set to
        log["kP"][:] = meta["kP"]
    if len(log["t"]) < 10:
        raise ShotError("The robot's shot log is empty. Run teleop, shoot, then press Stop.")
    return log, meta


def known(value):
    """The robot writes nan for what it doesn't know, and the page can't read that."""
    return None if math.isnan(value) else float(value)


def mean_between(t, values, start, end):
    """Mean of the rows between each start and end time. nan with fewer than 3 rows."""
    total = np.concatenate([[0], np.cumsum(values)])
    i, j = np.searchsorted(t, start), np.searchsorted(t, end)
    return np.where(j - i >= 3, (total[j] - total[i]) / np.maximum(j - i, 1), np.nan)


def ball_signal(log):
    """How much each moment looks like a ball hitting the flywheel, in units of the noise: the motor current goes up
    and the speed goes down. One ball is often too small to be sure of, so sync() adds up all the shots.
    Returns (times, signal)."""
    t = log["t"]
    times = np.arange(t[0], t[-1], 0.01)

    def jump(values):
        return mean_between(t, values, times, times + 0.2) - mean_between(t, values, times - 0.3, times)

    off = (np.diff(t, prepend=t[0]) > 0.3) | (np.diff(log["target"], prepend=log["target"][0]) != 0)
    spinning_up = off | (log["velocity"] < 0.85 * log["target"])
    steady = mean_between(t, spinning_up.astype(float), times - 0.3, times + 0.2) == 0

    signal, used = np.zeros(len(times)), 0
    for values, sign, least_noise in ((log["current"], 1, 0.02), (log["velocity"], -1, 5)):
        change = sign * jump(values)
        good = steady & np.isfinite(change)
        if good.sum() < 50:
            continue
        middle = np.median(change[good])
        noise = max(1.4826 * np.median(abs(change[good] - middle)), least_noise)
        signal += np.where(good, (change - middle) / noise, 0)
        used += 1
    return times, signal / math.sqrt(max(used, 1))


def shooter_kp(log, when):
    """The flywheel's kP at a shot. Returns (kP, True if it was worked out from the motor power), (None, False) if it
    isn't known. Older logs don't have kP, but Shooter.java sets power * battery / 12 to
    kS + kV * target + kP * (target - velocity), so at one target the slope against the velocity is kP."""
    t = log["t"]
    row = min(int(np.searchsorted(t, when)), len(t) - 1)
    if not math.isnan(log["kP"][row]):
        return float(f"{log['kP'][row]:.3g}"), False
    near = (abs(t - when) < 3) & (log["target"] == log["target"][row]) & (log["power"] > 0) & (log["power"] < 1)
    error = (log["target"] - log["velocity"])[near]
    power = (log["power"] * log["battery"])[near] / NOMINAL_VOLTS
    for _ in range(3):  # again without the rows that are off, like ones where the battery was read in between
        if len(error) < 20 or np.ptp(error) < 30:
            return None, False
        line = np.polyfit(error, power, 1)
        off = abs(np.polyval(line, error) - power)
        close = off <= max(3 * np.median(off), 2e-4)
        if close.all():
            break
        error, power = error[close], power[close]
    if len(error) < 0.7 * near.sum() or np.median(off) > 5e-4 or line[0] <= 0:
        return None, False
    return float(f"{line[0]:.3g}"), True


def robot_values(log, when, last):
    """What the robot was doing at a shot. last is when the one before it was, None for the first."""
    t, v = log["t"], log["velocity"]
    row = min(int(np.searchsorted(t, when)), len(t) - 1)
    before = float(mean_between(t, v, when - BEFORE[0], when - BEFORE[1]))
    around = log["turret_deg"][(t > when - 0.3) & (t < when + 0.1)]
    kp, worked_out = shooter_kp(log, when)
    return dict(t=float(when), velocity=before, kp=kp, kp_worked_out=worked_out,
                target=float(log["target"][row]), hood=known(log["hood"][row]),
                battery=known(log["battery"][row]), distance=known(log["distance"][row]),
                since=None if last is None else float(when - last),
                turret_moved=known(np.ptp(around)),
                dip=known(before - float(mean_between(t, v, when + 0.05, when + 0.25))))


def video_clock(path):
    """When the phone stamped the clip (unix seconds), None if it didn't."""
    with open(path, "rb") as f:
        size = f.seek(0, 2)
        for start in (0, max(0, size - 8_000_000)):
            f.seek(start)
            chunk = f.read(8_000_000)
            i = chunk.find(b"mvhd")
            if i < 0 or len(chunk) < i + 16:
                continue
            made = struct.unpack(">Q" if chunk[i + 4] else ">I",
                                 chunk[i + 8:i + (16 if chunk[i + 4] else 12)])[0]
            return made - 2082844800 if made > 3_000_000_000 else None  # mp4 counts from 1904
    return None


def sync(shots, log, clock_offset=None):
    """Slide the video along the log until the shots line up with what the balls did to the flywheel.

    clock_offset: rough guess from the phone and hub clocks. Breaks ties and rules out other runs.
    Returns ({shot index: when it was in the log}, message). Empty if it isn't sure.
    """
    few = len(shots) < 3 and clock_offset is not None  # then it's up to the clocks, so only look close to them
    video = np.array([s["video_t"] for s in shots])
    times, signal = ball_signal(log)
    if few:
        # turning the intake on looks like a ball too
        switched = log["t"][1:][np.diff(log["shooting"]) != 0]
        for t in switched:
            signal = np.where((times > t - 0.3) & (times < t + 0.5), 0, signal)
    offsets = np.arange(times[0] - video[-1], times[-1] - video[0], 0.01)
    if clock_offset is not None:
        offsets = offsets[abs(offsets - clock_offset) < (2 if few else CLOCKS_AGREE)]
        if not len(offsets):
            return {}, ("The robot log is from a different time than the video. If you haven't pressed Stop yet, do "
                        "that. If you have, check that the phone's and computer's clocks are right.")
    each = np.interp(offsets[:, None] + video, times, signal, left=0, right=0)  # a row per offset, a column per shot
    # one huge change, like the intake turning on, can't count for more than a ball does
    seen, score = (each > BALL_SEEN).sum(axis=1), np.clip(each, -3, 5).sum(axis=1)

    fits = []  # the best of each distinct way to line them up, the best one first
    for i in np.argsort(-score):
        if score[i] < 0.7 * score.max():
            break
        if all(abs(offsets[i] - offsets[k]) > 0.3 for k in fits):
            fits.append(i)
    best = fits[0]
    # a few shots can fit a run they aren't from by luck, like the last one, which the robot hands out until Stop
    least = len(shots) if few else max(3 if clock_offset is not None else 4, 0.7 * len(shots))
    if seen[best] < least or score[best] < (2 if few else 1) * BALL_SEEN * len(shots):
        return {}, ("Couldn't find these shots in the robot log, so flywheel data is left out. Film at least "
                    f"{4 if clock_offset is None else 3} shots, a second or two apart, and press Stop after them.")

    clear, how = len(fits) == 1 or score[best] - score[fits[1]] > TOO_CLOSE, ""
    if few:
        clear, how = len(fits) == 1, " using the clocks. With this few shots, check that it makes sense"
    elif len(fits) > 1 and clock_offset is not None:
        fits.sort(key=lambda i: abs(offsets[i] - clock_offset))
        gaps = [abs(offsets[i] - clock_offset) for i in fits[:2]]
        if gaps[0] < 4 and gaps[1] - gaps[0] > 3:
            best, clear, how = fits[0], True, " using the clocks"
    if not clear:
        return {}, ("Couldn't tell which robot shots these are, so flywheel data is left out. "
                    "Film at least 3 shots with uneven gaps between them.")
    near = np.flatnonzero(abs(offsets - offsets[best]) < 0.2)
    best = near[np.argmax(np.clip(each[near], -3, 15).sum(axis=1))]  # the exact time, from how sharp the changes are
    when = video + offsets[best]
    known_speed = np.isfinite(mean_between(log["t"], log["velocity"], when - BEFORE[0], when - BEFORE[1]))
    found = {i: float(w) for i, w in enumerate(when) if known_speed[i]}
    return found, f"Matched {len(found)} of {len(shots)} shots to the robot log{how}."


# ---------------------------------------------------------------- result

def average(values):
    """Mean and standard deviation, which needs at least 2 values."""
    return dict(mean=float(np.mean(values)), sd=float(np.std(values, ddof=1)) if len(values) > 1 else None)


def same_kp(robots):
    """{kP: the kP to show for it}. A worked-out kP is a little off, so ones within 3% count as the same."""
    count = Counter(r["kp"] for r in robots if r.get("kp"))
    recorded = {r["kp"] for r in robots if r.get("kp") and not r.get("kp_worked_out")}
    show = {}
    for kp in sorted(count, key=lambda k: (k not in recorded, -count[k], k)):  # recorded first, then the most common
        show[kp] = next((s for s in show.values() if abs(kp / s - 1) < 0.03), kp)
    return show


def setting(shot, kps):
    """Shots are only compared with others at the same flywheel target, hood position and kP."""
    r = shot.get("robot")
    return (round(r["target"]), None if r["hood"] is None else round(r["hood"], 3), kps.get(r.get("kp"))) if r else None


def by_setting(shots):
    groups, kps = {}, same_kp([s["robot"] for s in shots if s.get("robot")])
    for s in shots:
        groups.setdefault(setting(s, kps), []).append(s)
    return sorted(groups.items(), key=lambda kv: (kv[0] is None, kv[0] and (kv[0][0], kv[0][1] or 0, kv[0][2] or 0)))


def summarize(shots):
    """One entry per flywheel target + hood position + kP (or one for everything if there's no robot data)."""
    return [dict(target=key and key[0], hood=key and key[1], kp=key and key[2], shots=len(g),
                 kp_worked_out=all(s["robot"].get("kp_worked_out") for s in g) if key else False,
                 speed=average([s["speed"] for s in g]), angle=average([s["angle"] for s in g]),
                 speed_noise=float(np.sqrt(np.mean([s["noise"] ** 2 for s in g]))),
                 velocity=average([s["robot"]["velocity"] for s in g]) if key else None,
                 each=[dict(n=s["n"], video=s.get("video"), speed=s["speed"], angle=s["angle"],
                            hive=s.get("hive"), hive_higher=s.get("hive_higher"),
                            hive_filmed=s.get("hive_filmed"),
                            **{k: (s.get("robot") or {}).get(k) for k in ("velocity", "dip", "since", "battery", "ball")})
                       for s in g])
            for key, g in by_setting(shots)]


def right_gravity(gravity):
    """Whether balls fell about as fast as they should. If not, the speeds are off too."""
    return 0.87 < gravity / EXPECTED_G < 1.15


def notes(shots, groups, info):
    out = []
    if not right_gravity(info["gravity"]):
        out.append(f"Gravity came out {info['gravity']:.0f} in/s² instead of about {EXPECTED_G:.0f}, so speeds are "
                   "off. Check the ball size, and that the phone was level and square to the shot.")
    if info["shaky"]:
        out.append("The phone was moving. That was corrected, but a tripod or a stack of books is more accurate.")
    short = [str(s["n"]) for s in shots if s["frames"] / info["fps"] < SHORT_FLIGHT and not s.get("late")]
    if short:
        out.append(f"Shot{'s' * (len(short) > 1)} {', '.join(short)} left the picture too soon to measure well. "
                   "Move the phone back or aim it higher.")
    if info["bounces"]:
        out.append(f"Left out {info['bounces']} bounce{'s' * (info['bounces'] > 1)} off the floor.")
    if info["small"]:
        out.append(f"Left out {info['small']} ball{'s' * (info['small'] > 1)} that looked much smaller than the rest, "
                   "like a reflection or one far behind.")
    if info.get("elsewhere"):  # videos measured before this was added don't have it
        out.append(f"Left out {info['elsewhere']} ball{'s' * (info['elsewhere'] > 1)} that started far from where the "
                   "other shots start.")
    if info["slow"]:
        out.append(f"Left out {info['slow']} ball{'s' * (info['slow'] > 1)} that moved less than half as fast as the "
                   "fastest shot. That's usually one carried by hand.")
    late = [str(s["n"]) for s in shots if s.get("late")]
    if late:
        out.append(f"Shot{'s' * (len(late) > 1)} {', '.join(late)} only showed up partway through the flight. The "
                   "speed and angle are worked out back to where the other shots start, so they're less exact.")
    for s in shots:
        r = s.get("robot")
        if r and abs(r["velocity"] - r["target"]) > 0.08 * r["target"]:
            out.append(f"Shot {s['n']} was fired with the flywheel at {r['velocity']:.0f}, not {r['target']:.0f}. "
                       "Click its number above if it shouldn't count.")
    if info["fps"] < 120:
        out.append(f"This looks like {info['fps']:.0f} fps video. Use 240 fps slow-mo for better numbers.")
    if any(g["shots"] < 5 for g in groups):
        out.append("With fewer than 5 shots, the standard deviation is only a rough guess.")
    if any(g["speed"]["sd"] is not None and g["speed_noise"] > 0.7 * g["speed"]["sd"] for g in groups):
        out.append("The camera's own error is about as big as the standard deviation, so the shooter may be more "
                   "consistent than this shows.")
    return out


def first_picture(video):
    """The start of the video as a jpeg, to draw the paths on. They're lined up with that frame."""
    cap = open_video(video)
    try:
        ok, frame = cap.read()
    finally:
        cap.release()
    if not ok:
        raise ShotError("Couldn't read that video.")
    return cv2.imencode(".jpg", shrink(frame))[1].tobytes()


def background_points(picture):
    """Points in a video's start picture that can be found again in another video."""
    gray = cv2.imdecode(np.frombuffer(picture, np.uint8), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        return None
    points, looks = cv2.SIFT_create(2000).detectAndCompute(gray, None)
    return None if looks is None else (gray.shape, np.float32([p.pt for p in points]), looks)


def same_place(a, b):
    """Was the phone in the same spot for two videos? Then the background is the same size and in the same place."""
    if a is None or b is None or a[0] != b[0] or min(len(a[1]), len(b[1])) < 30:
        return False
    pairs = [m for m, other in cv2.BFMatcher().knnMatch(a[2], b[2], k=2) if m.distance < 0.75 * other.distance]
    if len(pairs) < 30:
        return False
    old, new = a[1][[m.queryIdx for m in pairs]], b[1][[m.trainIdx for m in pairs]]
    move, agree = cv2.estimateAffinePartial2D(old, new, method=cv2.RANSAC, ransacReprojThreshold=2)
    if move is None or agree.sum() < 30:
        return False
    middle = np.array(a[0][::-1]) / 2
    shift = np.hypot(*(move[:, :2] @ middle + move[:, 2] - middle))
    return abs(np.hypot(*move[:, 0]) - 1) < SAME_SIZE and shift < SAME_SPOT * max(a[0])


def ball_widths(shots):
    """{color: px}, what measure() turned pixels into inches with."""
    return {c: float(np.median([s["width_px"] for s in shots if s["color"] == c])) for c in {s["color"] for s in shots}}


def with_width(shots, info, own, shared):
    """The same shots and info, with the speeds for another ball width in px. own: the ball widths they have now."""
    change = {c: own[c] / shared[c] for c in own}
    shots = [dict(s, speed=s["speed"] * change[s["color"]], noise=s["noise"] * change[s["color"]]) for s in shots]
    return shots, dict(info, gravity=info["gravity"] * float(np.median(list(change.values()))))


def make_overlay(shots, times, moves, size):
    """What the page needs to draw the paths over the video. The paths are lined up with the first frame, and
    "moves" says where that is in every other frame. None if the phone was still."""
    return dict(width=size[0], height=size[1], times=[round(float(t), 4) for t in times],
                moves=moves and [[round(float(v), 5) for v in m.ravel()] for m in moves],
                shots=[dict(n=s["n"], frames=[int(f) for f in s["path_frames"]],
                            path=[[round(float(v), 1) for v in p] for p in s["path"]]) for s in shots])


def measure_video(video, cfg=None, progress=lambda step, done, left: None):
    """The slow part. Returns dict(shots, info, overlay).

    progress: called with what it's doing, how much is done (0 to 1) and the seconds left (None at the start)."""
    cfg = cfg or Settings()
    began = time.monotonic()

    def looking(p):
        spent = time.monotonic() - began
        # the measuring is usually about half as much work, but that depends on how long balls are in the air
        progress("Looking for balls in the air", 0.65 * p, spent * (1.5 / p - 1) if p > 0.02 else None)

    scene = first_look(video, looking)
    looked = time.monotonic()

    def measuring(p):
        spent = time.monotonic() - looked
        progress("Measuring the shots", 0.65 + 0.35 * p, spent * (1 / p - 1) if p > 0.05 else None)

    tracks = track_balls(video, scene, measuring)
    moves, times = scene.moves, scene.times
    shots, info = measure(tracks, times, cfg)
    info.update(shaky=moves is not None, frames=len(times), frames_measured=sum(b - a for a, b in scene.parts),
                look_seconds=looked - began, measure_seconds=time.monotonic() - looked)
    info["clock"] = video_clock(video)
    return dict(shots=shots, info=info, overlay=make_overlay(shots, times, moves, scene.still.shape[1::-1]))


def video_start(info, meta, now):
    """When the video started, in seconds of the log. Only a rough guess from the clocks, None without them."""
    if not (info["clock"] and now and "hub_now_ms" in meta and "start_ms" in meta):
        return None
    log_start = now - (meta["hub_now_ms"] - meta["start_ms"]) / 1000
    return info["clock"] - info["duration"] - log_start  # android stamps the end of the clip


def join_runs(info, logs):
    """One log text with every robot run that was going on around the video, for when the opmode was restarted while
    filming. logs: (text, when it was fetched). Returns (text, when it was fetched), None if there's only one run."""
    runs = {}
    for text, now in logs:
        try:
            log, meta = read_log(text)
        except ShotError:
            continue
        start = video_start(info, meta, now)
        if any(k.startswith("start_ms_") for k in meta):
            continue  # already joined, and its runs are in here on their own too
        if start is not None and -info["duration"] - CLOCKS_AGREE < start < log["t"][-1] + CLOCKS_AGREE:
            runs.setdefault(meta["start_ms"], (text, now))
    if len(runs) < 2:
        return None
    first = min(runs)
    joined, now = runs[first]
    head = next(line for line in joined.splitlines() if not line.startswith("#"))
    lines = joined.splitlines()
    for start in sorted(runs)[1:]:
        rows = [line for line in runs[start][0].splitlines() if line and not line.startswith("#")]
        if rows[0] != head:
            continue
        lines.insert(0, f"# start_ms_{len(lines)}={start:.0f}")
        for row in rows[1:]:
            t, rest = row.split(",", 1)
            lines.append(f"{float(t) + (start - first) / 1000:.4f},{rest}")
    return "\n".join(lines), now


def match_log(shots, info, log_text, now=None):
    """Adds what the robot was doing to each shot. now: this computer's clock (unix s) when the log was fetched.
    Returns (shots, message). The shots have no "robot" if it isn't sure."""
    shots = [{k: v for k, v in s.items() if k != "robot"} for s in shots]
    if not shots:
        return shots, "Every shot is left out."
    if not log_text:
        return shots, "No robot log, so this is video only."
    try:
        log, meta = read_log(log_text)
    except ShotError as e:
        return shots, str(e)
    when, message = sync(shots, log, video_start(info, meta, now))
    for i, t in when.items():
        shots[i]["robot"] = robot_values(log, t, t - shots[i]["video_t"] + shots[i - 1]["video_t"] if i else None)
    robots = [s["robot"] for s in shots if "robot" in s]
    ball = 0
    for r in robots:
        ball = ball + 1 if r["since"] is not None and r["since"] < BURST else 1
        r["ball"] = ball
    kps = set(same_kp(robots).values())
    if len(kps) == 1:  # it never changed, so a shot where it couldn't be worked out had the same one
        for r in robots:
            if r["kp"] is None:
                r.update(kp=min(kps), kp_worked_out=True)
    return shots, message


def summary(shots, info, message):
    """What the page shows."""
    groups = summarize(shots)
    return dict(shots=shots, groups=groups, info=info, sync=message, notes=notes(shots, groups, info))


def analyze(video, log_text=None, cfg=None, now=None):
    cfg = cfg or Settings()
    measured = measure_video(video, cfg)
    shots, message = match_log(measured["shots"], measured["info"], log_text, now)
    return summary(shots, measured["info"], message) | dict(overlay=measured["overlay"])


ROBOT_COLUMNS = {"target": "target", "velocity": "flywheel", "dip": "flywheel_dip", "since": "s_since_last_shot",
                 "ball": "ball_in_burst",
                 "hood": "hood", "kp": "kP", "kp_worked_out": "kP_worked_out", "battery": "battery_v",
                 "turret_moved": "turret_moved_deg",
                 "distance": "goal_distance_in"}


def to_csv(videos):
    """videos: (name, shots) for each one."""
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(["video", "shot", "color", "video_s", "exit_ft_s", "angle_deg", "camera_error_ft_s", "camera_error_deg",
                *ROBOT_COLUMNS.values()])
    for name, shots in videos:
        for s in shots:
            r = s.get("robot") or {}
            w.writerow([name, s["n"], s["color"], f"{s['video_t']:.3f}", f"{s['speed'] / 12:.3f}", f"{s['angle']:.2f}",
                        f"{s['noise'] / 12:.3f}", f"{s['angle_noise']:.3f}"] +
                       ["" if r.get(k) is None else round(r[k], 3) for k in ROBOT_COLUMNS])
    return out.getvalue()
