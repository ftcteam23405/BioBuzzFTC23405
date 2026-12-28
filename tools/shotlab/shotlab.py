"""Shot Lab: run this on the computer, scan the code with the phone, pick the slow-mo video.

    pip install -r requirements.txt
    python shotlab.py
"""
import argparse
import http.client
import json
import queue
import re
import shutil
import socket
import statistics
import subprocess
import threading
import time
import traceback
import urllib.request
import webbrowser
import zipfile
from dataclasses import asdict, fields
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2

from analyze import Settings, ShotError, background_points, ball_widths, first_picture, frame_count, join_runs, \
    match_log, measure_video, read_log, right_gravity, same_place, summarize, summary, to_csv, with_width
from hive import EXIT_FROM_CENTER, distances_in, filmed_to_opening, rest_of_path
from iphone import IPhone
from links import mark_logs, read_json, runs_of
from move import load_all, save_all
from phone import Phone, PhoneError

HERE = Path(__file__).parent
DATA = HERE / "data"
MAX_UPLOAD = 4 * 1024 ** 3
KEEP_LOGS = 50  # robot runs

lock = threading.Lock()
comparing = threading.Lock()
jobs = {}           # id -> job dict, newest last. all of it goes to the page
measured = {}       # id -> dict(shots, info), before the robot log is added
scales = {}         # file in data/scales -> (background points, pixels per inch)
compared = {}       # (id, id) -> True if the phone was in the same spot
work = queue.Queue()
settings = Settings()
robot_url = ""
log = dict(text=None, when=None, source=None)
phone = Phone()


def fetch_log(replace=True):
    """Grab the log from the robot. Keeps the last one if the robot can't be reached."""
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(robot_url, timeout=3) as r:
            text = r.read().decode()
        read_log(text)
    except (OSError, ValueError, http.client.HTTPException, ShotError):
        return False
    new = dict(text=text, when=time.time(), source="robot")
    keep_log(new)
    with lock:
        if replace or log["source"] != "from file":
            log.update(new)
    return True


def keep_log(one):
    """The robot only has its newest run, so every run it had is kept here for videos that are measured later."""
    start = read_log(one["text"])[1].get("start_ms")
    if start is None:
        return
    folder = DATA / "logs"
    folder.mkdir(parents=True, exist_ok=True)
    file = folder / f"{start:.0f}.json"
    if not file.exists():
        file.write_text(json.dumps(one), "utf-8")
    for old in sorted(folder.glob("*.json"), key=lambda f: f.stat().st_mtime)[:-KEEP_LOGS]:
        old.unlink()


def robot_has_new_run():
    """Only reads the start of the log, so checking often doesn't load the robot's WiFi."""
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(robot_url, timeout=3) as r:
            head = [r.readline().decode() for _ in range(2)]
    except (OSError, ValueError, http.client.HTTPException):
        return False
    start = next((x.split("=")[1].strip() for x in head if x.startswith("# start_ms=")), None)
    return start is not None and not (DATA / "logs" / f"{start}.json").exists()


def watch_robot():
    """Copies every run off the robot when it's done, usually after the video got here. Unmatched videos are tried
    again then."""
    while True:
        time.sleep(5)
        try:
            if not robot_has_new_run():
                continue
            with lock:
                unmatched = [j["id"] for j in jobs.values() if j["status"] == "done" and j["id"] in measured
                             and not any(s.get("robot") for s in j["result"]["shots"])]
            if fetch_log(replace=False):  # a log the person picked stays
                for job_id in unmatched:
                    work.put((job_id, False))
        except Exception:
            traceback.print_exc()  # and keep watching


def link_logs():
    """Marks the uploaded robot logs that go with a video, and puts their names on the page."""
    file = DATA / "linked_logs.json"
    with lock:
        done = [j for j in jobs.values() if j["status"] == "done"]
        # a video that's still loading keeps its mark
        busy = {j["name"] for j in jobs.values() if j["status"] != "done"}
    videos = {}
    for job in done:
        one = read_json(Path(job["path"]).with_name("log.json"), None)
        if one and any(s.get("robot") for s in job["result"]["shots"]):
            videos[job["name"]] = runs_of(one["text"], job["result"]["shots"])
    before = read_json(file, {})
    known = {log: [v for v in names if v not in busy] for log, names in before.items()}
    now = mark_logs(videos, known)
    for job in done:
        job["robot_logs"] = sorted(log for log, names in now.items() if job["name"] in names)
    for log, names in before.items():
        now[log] = sorted({*now.get(log, []), *(v for v in names if v in busy)})
    now = {log: names for log, names in now.items() if names}
    if now != before:
        file.write_text(json.dumps(now), "utf-8")


def keep_linking():
    """Logs often get copied off the robot after the video was measured, so this keeps looking."""
    while True:
        try:
            link_logs()
        except Exception:
            traceback.print_exc()
        time.sleep(10)


def new_job(name, status):
    with lock:
        job_id = str(max(time.time_ns() // 1_000_000, *(int(k) + 1 for k in jobs), 0))
        folder = DATA / job_id
        folder.mkdir(parents=True)
        job = jobs[job_id] = dict(id=job_id, name=name[:80], path=str(folder / "video.mp4"), status=status,
                                  progress=0, error=None, left_out=[])
    return job


def copy_from_phone(job):
    try:
        job["name"] = phone.fetch(job["path"])
        queue_job(job)
    except PhoneError as e:
        job.update(status="error", error=str(e))


iphone = IPhone(DATA / "iphone.json", begin=lambda name: new_job(name, "copying"), finish=lambda job: queue_job(job))


def compare(job):
    """Matches a measured video to the robot's log. The log it was matched to is kept with the video, because the
    robot only has its newest one."""
    with comparing:  # one at a time, so quick clicks can't finish in the wrong order
        compare_now(job)


def compare_now(job):
    folder, data = Path(job["path"]).parent, measured[job["id"]]
    if not (folder / "log.json").exists():
        fetch_log()  # takes seconds when the robot is off
    with lock:
        logs = [dict(log)]
        left_out = list(job["left_out"])
    if data["info"]["clock"]:  # without the phone's clock there's no telling the runs apart
        kept = sorted((DATA / "logs").glob("*.json"), key=lambda f: f.stat().st_mtime, reverse=True)
        logs += [json.loads(f.read_text("utf-8")) for f in kept]
    if (folder / "log.json").exists():
        logs.insert(0 if log["source"] != "from file" else 1, json.loads((folder / "log.json").read_text("utf-8")))
    shots = [s for s in data["shots"] if s["n"] not in left_out]
    message, note = None, ""
    for one in logs:
        found, said = match_log(shots, data["info"], one["text"], one["when"])
        message = message or said
        if any(s.get("robot") for s in found):
            break
    else:
        found, one = shots, None
    matched = sum("robot" in s for s in found)
    texts = [(o["text"], o["when"]) for o in logs if o["text"]]
    if matched < len(shots) and (joined := join_runs(data["info"], texts)):
        both, said_both = match_log(shots, data["info"], *joined)
        if sum("robot" in s for s in both) > matched:
            found, said, one = both, said_both, dict(text=joined[0], when=joined[1], source="robot")
    if one:
        shots, message = found, said
        note = "" if one["source"] == "robot" else f" (log: {one['source']})"
        (folder / "log.json").write_text(json.dumps(one), "utf-8")
    data["matched"] = shots, message + note
    share_widths(job)


def start_picture(job):
    file = Path(job["path"]).with_name("start.jpg")
    if not file.exists():
        file.write_bytes(first_picture(job["path"]))
    return file.read_bytes()


def share_widths(changed=None):
    """How wide the ball looks changes a little with the light, which made averages up to 9% different between videos.
    So videos filmed from the same spot all use the same ball width, the median of theirs. If something of a
    known size was filmed from there too, that gives the size instead."""
    with lock:
        videos = [(j, measured[k]) for k, j in jobs.items() if "matched" in measured.get(k, {}) and
                  j["status"] != "deleting"]
    spots = []
    for job, data in videos:
        if "points" not in data:
            try:
                data["points"] = background_points(start_picture(job))
            except (ShotError, OSError):
                data["points"] = None
        data["own"] = ball_widths(data["shots"])
        spot = next((s for s in spots if same_spot(s[0], job["id"])), None)
        if spot:
            spot.append(job["id"])
        else:
            spots.append([job["id"]])
    known = {spot[0]: measured_scale([measured[k]["points"] for k in spot]) for spot in spots}
    for job, data in videos:
        if job is not changed and job["status"] != "done":
            continue  # being measured again, so it gets here by itself
        spot = next(s for s in spots if job["id"] in s)
        shared = {c: statistics.median(measured[k]["own"][c] for k in spot if c in measured[k]["own"])
                  for c in data["own"]}
        scale = known[spot[0]]
        if scale:
            size = {c: scale * getattr(settings, c + "_in") for c in shared}
            # held too far back or too close, it's the wrong size, and then the balls fall too fast or too slowly
            fall = statistics.median(with_width(measured[k]["shots"], measured[k]["info"], measured[k]["own"],
                                                {c: scale * getattr(settings, c + "_in") for c in measured[k]["own"]}
                                                )[1]["gravity"] for k in spot)
            if right_gravity(fall):
                shared = size
            else:
                scale = 0
        if job is changed or data.get("shared") != (shared, len(spot), exit_height()):
            data["shared"] = shared, len(spot), exit_height()
            show_result(job, data, shared, len(spot), scale)


def measured_scale(spot):
    """Pixels per inch at the spot these videos were filmed from, if something of a known size was filmed there. None if not.
    data/scales has a <name>.jpg (the start picture of that video) and a <name>.json with px_per_inch for each spot."""
    for file in sorted((DATA / "scales").glob("*.json")):
        if file not in scales:
            scales[file] = (background_points(file.with_suffix(".jpg").read_bytes()),
                            float(json.loads(file.read_text("utf-8"))["px_per_inch"]))
        there, px_per_inch = scales[file]
        if any(same_place(there, points) for points in spot):
            return px_per_inch
    return None


def same_spot(a, b):
    if (a, b) not in compared:
        compared[a, b] = same_place(measured[a]["points"], measured[b]["points"])
    return compared[a, b]


def exit_height():
    """How high the ball is above the floor when it leaves the shooter, in inches. It starts as the height of the
    Limelight's lens, which is about as high."""
    return read_json(DATA / "hive.json", {}).get("exit_height", 14.3)


def add_hive(shots, info):
    """How far away the hive can be for each shot to go in, and where to draw it on the video."""
    size = {c: getattr(settings, c + "_in") / px for c, px in info["shared_px"].items()}
    seen = [s for s in shots if not s.get("late")] or shots
    if not seen or not all(s["path"] for s in shots):
        return
    x, y = (statistics.median(s["path"][0][k] for s in seen) for k in (0, 1))
    side = 1 if statistics.median(s["path"][-1][0] - s["path"][0][0] for s in seen) > 0 else -1
    info["hive"] = dict(start=[x, y], side=side, px_per_inch=1 / next(iter(size.values())), exit_height=exit_height(),
                        exit_from_center=EXIT_FROM_CENTER)
    for s in shots:
        inch = size[s["color"]]
        path = [((px - x) * side * inch, (y - py) * inch) for px, py in s["path"]]
        ball = getattr(settings, s["color"] + "_in")
        s["hive"] = distances_in(path, info["fps"], exit_height(), ball)
        s["hive_filmed"] = filmed_to_opening(path, exit_height())
        rest = rest_of_path(path, info["fps"])
        if rest is not None:  # to draw it, down to a bit below the opening
            rest = [p for p in rest[::5].tolist() if p[1] > 45 - exit_height() or len(path) < 2 or p[1] > path[-1][1]]
            s["rest"] = [[round(x + side * f / inch, 1), round(y - u / inch, 1)] for f, u in rest]
        s["hive_higher"] = distances_in(path, info["fps"], exit_height() + 1, ball)


def show_result(job, data, shared, videos, scale):
    folder, (shots, message) = Path(job["path"]).parent, data["matched"]
    shots, info = with_width(shots, data["info"], data["own"], shared)
    info.update(ball_px=data["own"], shared_px=shared, same_spot=videos, px_per_inch=scale)
    add_hive(shots, info)
    result = summary(shots, info, message)
    # not write_text, it doubles the line ends on Windows
    (folder / "shots.csv").write_bytes(to_csv([(job["name"], shots)]).encode())
    result["shots"] = [{k: v for k, v in s.items() if k not in ("path", "path_frames")} for s in shots]
    with lock:
        if job["status"] != "deleting":
            job.update(status="done", result=result, version=time.time())


def measure_job(job):
    """Finds the shots in a video, and says in the terminal how that's going."""
    folder, said = Path(job["path"]).parent, 0

    def progress(step, done, left):
        nonlocal said
        job.update(progress=done, step=step, left=left)
        if left is not None and time.monotonic() - said > 10:
            said = time.monotonic()
            print(f"  {job['name']}: {step.lower()}, {100 * done:.0f}% done, about {left:.0f} s left")

    print(f"{job['name']}: started")
    data = measure_video(job["path"], Settings(**asdict(settings)), progress)
    info = data["info"]
    print(f"{job['name']}: {len(data['shots'])} shots. Looked through {info['frames']} frames in "
          f"{info['look_seconds']:.0f} s, then measured {info['frames_measured']} of them in "
          f"{info['measure_seconds']:.0f} s")
    (folder / "overlay.json").write_text(json.dumps(data.pop("overlay")))
    (folder / "measured.json").write_text(json.dumps(dict(data, name=job["name"]), default=float), "utf-8")
    # the shots can have other numbers now, so find the ones that were left out by their time
    before = measured.get(job["id"], dict(shots=[]))["shots"]
    gone = [s["video_t"] for s in before if s["n"] in job["left_out"]]
    measured[job["id"]] = data
    whole = [n for n in job["left_out"] if n == WHOLE_VIDEO]
    job["left_out"] = whole + [s["n"] for s in data["shots"] if any(abs(s["video_t"] - t) < 0.1 for t in gone)]
    (folder / "left_out.json").write_text(json.dumps(job["left_out"]))


def worker():
    while True:
        job_id, measure = work.get()
        with lock:
            job = jobs.get(job_id)
            if not job or job["status"] == "deleting":
                continue
            if measure:
                job.update(status="working", progress=0, step="Starting", left=None, error=None)
        try:
            if measure:
                measure_job(job)
            compare(job)
        except ShotError as e:
            job.update(status="error", error=str(e))
        except Exception:
            traceback.print_exc()
            job.update(status="error", error="Something broke. The details are in the terminal on the computer.")


def load_videos():
    """Puts the videos from last time, or from another computer, on the page. Ones that were measured only need their log matched."""
    for folder in sorted((f for f in DATA.glob("*") if f.name.isdigit()), key=lambda f: int(f.name)):
        if folder.name in jobs or not (folder / "video.mp4").exists():
            continue
        name = time.strftime("Video from %b %d, %H:%M", time.localtime(int(folder.name) / 1000))
        job = jobs[folder.name] = dict(id=folder.name, name=name, path=str(folder / "video.mp4"), status="kept",
                                       progress=0, error=None, video=True, left_out=[])
        try:
            data = json.loads((folder / "measured.json").read_text("utf-8"))
            job["name"] = data.pop("name")
            if (folder / "left_out.json").exists():
                job["left_out"] = json.loads((folder / "left_out.json").read_text())
            measured[folder.name] = data
            job["status"] = "loading"
            work.put((folder.name, False))
        except (OSError, ValueError, KeyError):
            pass  # never measured, so it waits for the button


def make_playable(job):
    """Phones film in HEVC, which some browsers can't play. This makes an H.264 copy just for watching."""
    source = Path(job["path"])
    copy, part = source.with_name("play.mp4"), source.with_name("part.mp4")
    try:
        import imageio_ffmpeg  # only needed here, so Shot Lab still runs without it
        total = max(frame_count(source), 1)
        run = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-y", "-i", str(source), "-an",
                                "-vf", "scale='min(1280,iw)':-2", "-c:v", "libx264", "-preset", "superfast",
                                "-crf", "23", "-pix_fmt", "yuv420p", "-g", "15", "-movflags", "+faststart",
                                "-progress", "pipe:1", str(part)],
                               stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True)
        for line in run.stdout:
            if line.startswith("frame="):
                job["copy_progress"] = min(int(line[6:]) / total, 1)
        if run.wait():
            raise OSError("ffmpeg failed")
        part.replace(copy)
        job["copy"] = "ready"
    except ImportError:
        job["copy"] = "missing"
    except (OSError, ValueError, ShotError):
        traceback.print_exc()
        job["copy"] = "failed"


def queue_job(job):
    with lock:
        if job["status"] == "deleting":
            return
        job.update(status="waiting", progress=0, video=True)
    work.put((job["id"], True))


WHOLE_VIDEO = 0  # in a video's left_out next to shot numbers: it isn't counted with the other videos


def matched_videos():
    """(name, shots) of every video that counts, with only the shots that were matched to the robot."""
    with lock:
        done = [(j["name"], j["result"]["shots"]) for j in jobs.values()
                if j["status"] == "done" and WHOLE_VIDEO not in j["left_out"]]
    videos = [(name, [s for s in shots if s.get("robot")]) for name, shots in done]
    return [v for v in videos if v[1]]


def all_together():
    """Every matched shot from every video, so settings filmed in different videos can be compared."""
    videos = matched_videos()
    if len(videos) < 2:
        return None
    shots = [dict(s, video=name) for name, video in videos for s in video]
    with lock:
        finished = [j for j in jobs.values() if j["status"] == "done" and j["result"]["info"]["shared_px"]]
    names = [name for name, _ in videos]
    wrong = [j["name"] for j in finished if j["name"] in names and not right_gravity(j["result"]["info"]["gravity"])]
    return dict(videos=len(videos), groups=summarize(shots), other_spot=other_spot(finished), wrong_gravity=wrong)


def other_spot(finished):
    """The names of videos from an old camera position, whose speeds can't be compared well with the rest."""
    infos = {j["name"]: j["result"]["info"] for j in sorted(finished, key=lambda j: j["id"])}
    if any(i.get("px_per_inch") for i in infos.values()):  # an object of a known size was filmed for some of them
        return [name for name, i in infos.items() if not i.get("px_per_inch")]
    newest = list(infos.values())[-1]["shared_px"] if infos else {}
    return [name for name, i in infos.items()
            if any(abs(px / newest[c] - 1) > 0.04 for c, px in i["shared_px"].items() if c in newest)]


def delete_job(job):
    """Deletes a video and its results from this computer. The phone keeps its own copy."""
    with lock:
        before = job["status"]
        if before not in ("done", "error", "waiting", "kept") or job.get("copy") == "making":
            raise ShotError("Shot Lab is still working on that video. Try again when it's done.")
        job["status"] = "deleting"
    for wait in (0, 0.2, 0.5, 1, 2):  # Windows can't delete a file while the page is still loading it
        time.sleep(wait)
        try:
            # the videos go first, so if one is stuck the results are still there
            for file in sorted(Path(job["path"]).parent.glob("*"), key=lambda f: f.suffix != ".mp4"):
                file.unlink()
            Path(job["path"]).parent.rmdir()
            break
        except OSError:
            continue
    else:
        job["status"] = before
        raise ShotError("That video is open somewhere else. Close it and try again.")
    with lock:
        del jobs[job["id"]]
        measured.pop(job["id"], None)
    with comparing:
        share_widths()


def my_ip():
    """This computer's address on the robot's WiFi, or whatever network it's on."""
    host = urlparse(robot_url).hostname
    for target in (host, "8.8.8.8"):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            try:
                s.connect((target, 80))
                ip = s.getsockname()[0]
            except OSError:
                continue
        if target != host or ip.rsplit(".", 1)[0] == host.rsplit(".", 1)[0]:
            return ip
    return "127.0.0.1"


def qr(text):
    big = cv2.resize(cv2.QRCodeEncoder.create().encode(text), None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
    return cv2.imencode(".png", big)[1].tobytes()


FILE_TYPES = {".jpg": "image/jpeg", ".csv": "text/csv", ".json": "application/json"}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, body, kind="application/json", code=200):
        if not isinstance(body, bytes):
            body = (body if isinstance(body, str) else json.dumps(body)).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_video(self, file):
        """Browsers ask for a video in pieces, and can't skip around in it without that."""
        size = file.stat().st_size
        start, end = 0, size - 1
        asked = re.fullmatch(r"bytes=(\d*)-(\d*)", self.headers.get("Range", ""))
        if asked and any(asked.groups()):
            if asked[1]:
                start, end = int(asked[1]), min(int(asked[2] or end), end)
            else:
                start = max(size - int(asked[2]), 0)
            if start > end:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return
            self.send_response(206)
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        else:
            self.send_response(200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Content-Length", str(end - start + 1))
        self.send_header("Accept-Ranges", "bytes")
        self.end_headers()
        left = end - start + 1
        try:
            with open(file, "rb") as f:
                f.seek(start)
                while left:
                    chunk = f.read(min(1 << 18, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)
        except OSError:
            pass  # the browser hangs up whenever it has enough

    def send_everything(self):
        with lock:
            busy = [k for k, j in jobs.items() if j["status"] in ("uploading", "copying", "deleting")]
        self.send_response(200)
        self.send_header("Content-Type", "application/zip")
        self.send_header("Content-Disposition", f'attachment; filename="shot-lab-{time.strftime("%Y-%m-%d")}.zip"')
        self.end_headers()
        try:
            save_all(DATA, self.wfile, busy)
        except OSError:
            traceback.print_exc()  # cancelled, or a file went away. the zip has no ending then, so it won't load

    def take_everything(self, size):
        if not self.at_computer():
            return self.reply({"error": "Only the computer running Shot Lab can do that."}, code=403)
        DATA.mkdir(parents=True, exist_ok=True)
        file = DATA / f"loading-{time.time_ns()}.part"
        try:
            if shutil.disk_usage(DATA).free < 2.1 * size:  # the file and what's in it
                return self.reply({"error": "There isn't enough free space on this computer."}, code=507)
            with open(file, "wb") as f:
                while size and (chunk := self.rfile.read(min(1 << 20, size))):
                    f.write(chunk)
                    size -= len(chunk)
            new = load_all(DATA, file)
        except (zipfile.BadZipFile, EOFError, OSError, ValueError):
            traceback.print_exc()
            return self.reply({"error": "That file isn't complete, or it isn't from Shot Lab. Save it again."}, code=400)
        finally:
            file.unlink(missing_ok=True)
        load_videos()
        self.reply({"ok": True, "new": len(new)})

    def at_computer(self):
        """The phone's camera is only for whoever sits at this computer, not everyone on the WiFi."""
        return self.client_address[0] == "127.0.0.1"

    def do_GET(self):
        url = urlparse(self.path)
        path = url.path
        if path == "/":
            return self.reply((HERE / "page.html").read_bytes(), "text/html; charset=utf-8")
        if path == "/api/state":
            with lock:
                info = dict(when=log["when"], source=log["source"])
            shown = [{k: v for k, v in j.items() if k != "path"} for j in reversed(list(jobs.values()))]
            return self.reply(dict(jobs=shown, all=all_together(), settings=asdict(settings), exit_height=exit_height(), log=info, url=self.server.phone_url,
                                   recording=phone.recording, wireless=phone.wireless, pair=phone.pair_note,
                                   iphone=dict(on=iphone.on, known=bool(iphone.id), pairing=iphone.pairing, note=iphone.note)))
        if path == "/all.csv":
            return self.reply(to_csv(matched_videos()).encode(), "text/csv")
        if path == "/everything.zip" and self.at_computer():
            return self.send_everything()
        if path == "/phone.jpg" and self.at_computer():
            try:
                turn = int(parse_qs(url.query).get("turn", ["0"])[0])
                return self.reply(phone.picture(turn), "image/jpeg")
            except (PhoneError, ValueError) as e:
                return self.reply({"error": str(e)}, code=409)
        if path == "/qr.png":
            return self.reply(qr(self.server.phone_url), "image/png")
        if path == "/pair.png" and self.at_computer():
            return self.reply(qr(phone.pair_code()), "image/png")
        m = re.fullmatch(r"/result/(\d+)/(video|play)\.mp4", path)
        if m and m[1] in jobs and jobs[m[1]].get("video"):
            file = Path(jobs[m[1]]["path"]).with_name(m[2] + ".mp4")
            if file.exists():
                return self.send_video(file)
        m = re.fullmatch(r"/result/(\d+)/(start\.jpg|shots\.csv|overlay\.json)", path)
        if m and m[1] in jobs:
            file = Path(jobs[m[1]]["path"]).parent / m[2]
            if m[2] == "start.jpg" and not file.exists() and jobs[m[1]].get("video"):
                try:
                    start_picture(jobs[m[1]])
                except (ShotError, OSError):
                    return self.reply({"error": "Couldn't read that video."}, code=404)
            if file.exists():
                return self.reply(file.read_bytes(), FILE_TYPES[Path(m[2]).suffix])
        self.reply({"error": "not found"}, code=404)

    def do_POST(self):
        url = urlparse(self.path)
        try:
            size = int(self.headers.get("Content-Length", 0))
        except ValueError:
            size = -1
        if url.path == "/api/everything" and size > 0:
            return self.take_everything(size)
        if not 0 <= size <= MAX_UPLOAD:
            return self.reply({"error": "That file is too big."}, code=413)
        if url.path == "/api/video":
            return self.take_video(size, parse_qs(url.query).get("name", ["video"])[0])
        body = self.rfile.read(size)
        if url.path in ("/api/camera", "/api/record", "/api/finish", "/api/pair"):
            return self.use_phone(url.path, body)
        if url.path == "/api/iphone":
            return self.use_iphone(body)
        if url.path == "/api/delete":
            job = jobs.get(body.decode(errors="replace"))
            if job:  # if it's already gone, that's what was asked for
                try:
                    delete_job(job)
                except ShotError as e:
                    return self.reply({"error": str(e)}, code=409)
            return self.reply({"ok": True})
        if url.path == "/api/playable":
            job = jobs.get(body.decode(errors="replace"))
            if not job or not job.get("video"):
                return self.reply({"error": "not found"}, code=404)
            with lock:
                begin = job.get("copy") in (None, "failed", "missing") and job["status"] != "deleting"
                if begin:
                    job.update(copy="making", copy_progress=0)
            if begin:
                threading.Thread(target=make_playable, args=(job,), daemon=True).start()
            return self.reply({"ok": True})
        if url.path in ("/api/measure", "/api/leave_out"):
            return self.change_video(url.path, body)
        remeasure = False
        try:
            if url.path == "/api/log":
                text = body.decode()
                read_log(text)
                with lock:
                    log.update(text=text, when=None, source="from file")
            elif url.path == "/api/settings":
                new = json.loads(body)
                values = {f.name: float(new[f.name]) for f in fields(Settings)}
                if min(values["yellow_in"], values["blue_in"]) <= 0:
                    raise ValueError
                for k, v in values.items():
                    setattr(settings, k, v)
                remeasure = True
            elif url.path == "/api/exit_height":
                height = float(body)
                if not 2 <= height <= 50:
                    raise ValueError
                with comparing:
                    DATA.mkdir(parents=True, exist_ok=True)
                    (DATA / "hive.json").write_text(json.dumps(dict(exit_height=height)))
                    share_widths()
                return self.reply({"ok": True})
            elif url.path == "/api/rerun":
                fetch_log()
            else:
                return self.reply({"error": "not found"}, code=404)
        except ShotError as e:
            return self.reply({"error": str(e)}, code=400)
        except (ValueError, KeyError, TypeError):
            return self.reply({"error": "Those values don't look right."}, code=400)
        # any of these changes the answer, so redo the newest video
        if jobs:
            newest = list(jobs.values())[-1]
            if remeasure or newest["id"] not in measured:
                if newest["status"] in ("done", "error"):
                    queue_job(newest)
            else:
                work.put((newest["id"], False))
        self.reply({"ok": True})

    def change_video(self, path, body):
        """Measure a video again, or leave a shot (or 0, the whole video) out of the numbers, or put it back."""
        try:
            asked = json.loads(body)
            job, shot = jobs[asked["id"]], int(asked.get("shot", 0))
        except (ValueError, KeyError, TypeError):
            return self.reply({"error": "not found"}, code=404)
        if job["status"] not in ("done", "error", "kept"):
            return self.reply({"error": "Shot Lab is still working on that video."}, code=409)
        if path == "/api/measure":
            queue_job(job)
        elif job["id"] in measured:
            with lock:
                job["left_out"] = sorted(set(job["left_out"]) ^ {shot})
            Path(job["path"]).with_name("left_out.json").write_text(json.dumps(job["left_out"]))
            compare(job)  # not in the queue, or it would wait for a video that's being measured
        self.reply({"ok": True})

    def use_phone(self, path, body):
        if not self.at_computer():
            return self.reply({"error": "Only the computer running Shot Lab can do that."}, code=403)
        try:
            if path == "/api/camera":
                phone.open_camera()
            elif path == "/api/pair":
                new = json.loads(body)
                phone.pair(new["address"].strip(), new["code"].strip(), new["connect"].strip() or None)
            elif path == "/api/record":
                phone.start()
            elif phone.stop():
                job = new_job("New video", "copying")
                threading.Thread(target=copy_from_phone, args=(job,), daemon=True).start()
        except PhoneError as e:
            return self.reply({"error": str(e)}, code=409)
        except (ValueError, KeyError, TypeError, AttributeError):
            return self.reply({"error": "Those values don't look right."}, code=400)
        self.reply({"ok": True})

    def use_iphone(self, body):
        if not self.at_computer():
            return self.reply({"error": "Only the computer running Shot Lab can do that."}, code=403)
        if body == b"connect":
            iphone.pairing = True
        elif body in (b"on", b"off"):
            iphone.switch(body == b"on")
        else:
            return self.reply({"error": "not found"}, code=404)
        self.reply({"ok": True})

    def take_video(self, size, name):
        job = new_job(name, "uploading")
        left = size
        try:
            with open(job["path"], "wb") as f:
                while left:
                    chunk = self.rfile.read(min(1 << 20, left))
                    if not chunk:
                        break
                    f.write(chunk)
                    left -= len(chunk)
                    job["progress"] = 1 - left / size
        except OSError:
            pass
        if left or not size:
            job.update(status="error", error="The upload was cut off. Try sending it again.")
            return self.reply({"error": job["error"]}, code=400)
        queue_job(job)
        self.reply({"ok": True})


def main():
    global robot_url
    ap = argparse.ArgumentParser(description="Phone slow-mo + robot log = how consistent the shooter is")
    ap.add_argument("--port", type=int, default=8123)
    ap.add_argument("--robot", default="192.168.43.1", help="the Control Hub's address")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()
    robot_url = f"http://{args.robot}:8080/shotlog"

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.phone_url = f"http://{my_ip()}:{args.port}"
    for half in DATA.glob("*/video.part"):  # Shot Lab was closed while an iPhone video was copying
        shutil.rmtree(half.parent)
    load_videos()
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=watch_robot, daemon=True).start()
    threading.Thread(target=keep_linking, daemon=True).start()
    threading.Thread(target=iphone.watch, daemon=True).start()
    print(f"Shot Lab is running.\n  On this computer: http://localhost:{args.port}\n  On the phone:     {server.phone_url}")
    if not args.no_browser:
        webbrowser.open(f"http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
