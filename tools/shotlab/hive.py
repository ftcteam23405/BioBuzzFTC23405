"""Would a shot go in the hive? Seen from the side, with the robot facing the raised cell straight on.

Sizes are from the competition manual, section 9.6 (version TU06), in inches.
"""
import math

import numpy as np

from analyze import G

OPENING_BOTTOM = 53.5  # above the tiles
OPENING = 14           # from the bottom of the opening to its highest point, along the opening
TILT = math.radians(30)  # the opening leans back this much when its cell is up
DRAG = 0.0013  # for a pollen, per inch. 100 filmed shots gave 0.00125
DISTANCES = np.arange(20, 200.1, 0.5)  # from the robot's center to the bottom front edge of the opening
# how far the ball is in front of the robot's center when it leaves the shooter. measured from the turret's center, which
# is 1.5 in behind the robot's, so it's up to 1.5 in more or less depending on which way the robot faces
EXIT_FROM_CENTER = 0.85


def rest_of_path(path, fps):
    """Where the ball probably went after it was last seen, from its speed then, gravity and air drag.
    None if it was seen too shortly to know its speed."""
    last = np.asarray(path, float)[-int(0.3 * fps):]
    if len(last) < 0.15 * fps:
        return None
    t = np.arange(1 - len(last), 1) / fps
    curves = [np.polyfit(t, last[:, k], 2) for k in (0, 1)]
    (x, y), (vx, vy), rest = [c[2] for c in curves], [c[1] for c in curves], []
    for _ in range(int(1.5 * fps)):
        slower = 1 - DRAG * math.hypot(vx, vy) / fps
        vx, vy = vx * slower, vy * slower - G / fps
        x, y = x + vx / fps, y + vy / fps
        rest.append((x, y))
    return np.array(rest)


def whole_path(path, fps):
    """The path with more points, going on after the ball was last seen. None if it was seen too shortly for that.
    path: (forward, up) in inches for every frame."""
    rest = rest_of_path(path, fps)
    if rest is None:
        return None
    path = np.vstack([path, rest])
    i, fine = np.arange(len(path)), np.arange(0, len(path) - 1, 0.25)
    return np.column_stack([np.interp(fine, i, path[:, k]) for k in (0, 1)])


def filmed_to_opening(path, exit_height):
    """Whether the ball was still in the picture when it had come down to the bottom of the opening."""
    return path[-1][1] <= OPENING_BOTTOM - exit_height and max(up for _, up in path) > OPENING_BOTTOM - exit_height


def distances_in(path, fps, exit_height, ball):
    """[nearest, furthest] the hive can be for this shot to go in, [] if it never does, None if there's no telling.
    path: (forward, up) in inches from where the ball leaves the shooter. ball: its diameter."""
    path = whole_path(path, fps)
    if path is None:
        return None
    up = np.array([math.sin(TILT), math.cos(TILT)])        # along the opening
    inside = np.array([math.cos(TILT), -math.sin(TILT)])   # through it
    good = []
    for distance in DISTANCES:
        p = path + [EXIT_FROM_CENTER - distance, exit_height - OPENING_BOTTOM]  # from the bottom edge of the opening
        depth = p @ inside
        through = np.flatnonzero((depth[:-1] < 0) & (depth[1:] >= 0))
        if len(through) and 0 < p[through[0]] @ up < OPENING:
            near = p[:through[0] + 60]
            edges = min(np.hypot(*near.T).min(), np.hypot(*(near - OPENING * up).T).min())
            if edges >= ball / 2:  # the whole ball clears the top and bottom edge
                good.append(float(distance))
    if not good:
        return []
    # a flat shot can also go in from right below, while it's still going up. that's too close to be useful
    gaps = np.flatnonzero(np.diff(good) > 0.5)
    return [good[gaps[-1] + 1] if len(gaps) else good[0], good[-1]]
