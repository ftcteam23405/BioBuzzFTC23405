"""Marks the robot logs that tools/robotlogs uploads with the Shot Lab videos they go with."""
import json
import os
import time
from pathlib import Path

from analyze import read_log

INFO = Path(os.environ.get("ROBOTLOGS_DIR", Path.home() / "RobotLogs")) / "info"  # one .json per log
CLOSE_MS = 3000  # both times come from the robot's clock, but the opmode's start and the log's don't fall together


def runs_of(log_text, shots):
    """When the robot runs started that these shots are from (ms, the robot's clock)."""
    meta = read_log(log_text)[1]
    starts = sorted(v for k, v in meta.items() if k.startswith("start_ms"))
    used = set()
    for shot in shots:
        if shot.get("robot"):
            when = starts[0] + 1000 * shot["robot"]["t"] if starts else 0
            used.update([s for s in starts if s <= when][-1:])
    return sorted(used)


def read_json(path, default):
    try:
        return json.loads(path.read_text("utf-8"))
    except (OSError, ValueError):
        return default


def mark_logs(videos, before):
    """Writes each video's name in the info of the logs it goes with.

    videos: {video name: [when its runs started]}. before: what this returned last time, so names that no longer
    belong are taken out, but ones from another computer stay. Returns {log name: [video names]}.
    """
    infos = {p: read_json(p, {}) for p in INFO.glob("*.json")}
    now = {}
    for video, starts in videos.items():
        for start in starts:
            near = [(abs(i["started"] - start), p) for p, i in infos.items() if i.get("started")]
            if near and min(near)[0] < CLOSE_MS:
                now.setdefault(min(near)[1].stem, []).append(video)
    for path in infos:
        for wait in (0, 0.2, 0.5, 1):  # Windows won't replace a file that Robot logs has open
            time.sleep(wait)
            info = read_json(path, None)  # again, because Robot logs changes these files too
            if info is None:
                continue
            has = info.get("shot_lab") or []
            wanted = sorted({v for v in has if v not in before.get(path.stem, [])} | set(now.get(path.stem, [])))
            if wanted == sorted(has):
                break
            part = path.with_suffix(".shotlab.part")  # git ignores *.part
            try:
                part.write_text(json.dumps({**info, "shot_lab": wanted}, indent=1) + "\n", "utf-8")
                part.replace(path)
                break
            except OSError:
                continue
        else:
            raise OSError(f"couldn't mark {path.name}, trying again soon")
    return now
