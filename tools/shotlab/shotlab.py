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
import subprocess
import threading
import time
import traceback
import urllib.request
import webbrowser
from dataclasses import asdict, fields
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2

from analyze import Settings, ShotError, analyze, explain, frame_count, read_log, summarize, to_csv
from phone import Phone, PhoneError

HERE = Path(__file__).parent
DATA = HERE / "data"
MAX_UPLOAD = 4 * 1024 ** 3

lock = threading.Lock()
jobs = {}           # id -> job dict, newest last
work = queue.Queue()
settings = Settings()
robot_url = ""
log = dict(text=None, when=None, source=None)
phone = Phone()


def fetch_log():
    """Grab the log from the robot. Keeps the last one if the robot can't be reached."""
    try:
        with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(robot_url, timeout=3) as r:
            text = r.read().decode()
        read_log(text)
    except (OSError, ValueError, http.client.HTTPException, ShotError):
        return False
    with lock:
        log.update(text=text, when=time.time(), source="robot")
    return True


def run_of(text):
    """The log without the hub's clock, which is different on every download."""
    return "\n".join(x for x in (text or "").splitlines() if not x.startswith("# hub_now_ms"))


def watch_robot():
    """The robot only saves its log on Stop, usually after the video got here. Redo unmatched videos then."""
    while True:
        time.sleep(3)
        with lock:
            unmatched = [j for j in jobs.values()
                         if j["status"] == "done" and not any(s.get("robot") for s in j["result"]["shots"])]
            old, source = run_of(log["text"]), log["source"]
        if unmatched and source != "from file" and fetch_log() and run_of(log["text"]) != old:
            for job in unmatched:
                queue_job(job)


def new_job(name, status):
    with lock:
        job_id = str(max(time.time_ns() // 1_000_000, *(int(k) + 1 for k in jobs), 0))
        folder = DATA / job_id
        folder.mkdir(parents=True)
        job = jobs[job_id] = dict(id=job_id, name=name[:80], path=str(folder / "video.mp4"), status=status,
                                  progress=0, error=None)
    return job


def copy_from_phone(job):
    try:
        job["name"] = phone.fetch(job["path"])
        queue_job(job)
    except PhoneError as e:
        job.update(status="error", error=str(e))


def worker():
    while True:
        job_id = work.get()
        with lock:
            job = jobs.get(job_id)
            if not job or job["status"] == "deleting":
                continue
            job.update(status="working", progress=0, error=None)
        try:
            fetch_log()
            with lock:
                text, when, source, cfg = log["text"], log["when"], log["source"], Settings(**asdict(settings))
            result = analyze(job["path"], text, cfg, when, lambda p: job.update(progress=p))
            folder = Path(job["path"]).parent
            cv2.imwrite(str(folder / "paths.jpg"), result.pop("image"))
            # not write_text, it doubles the line ends on Windows
            (folder / "shots.csv").write_bytes(to_csv([(job["name"], result["shots"])]).encode())
            (folder / "overlay.json").write_text(json.dumps(result.pop("overlay")))
            for s in result["shots"]:
                del s["path"], s["path_frames"]
            if source and source != "robot":
                result["sync"] += f" (log: {source})"
            job.update(status="done", result=result, version=time.time())
        except ShotError as e:
            job.update(status="error", error=str(e))
        except Exception:
            traceback.print_exc()
            job.update(status="error", error="Something broke. The details are in the terminal on the computer.")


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
    work.put(job["id"])


def matched_videos():
    """(name, shots) of every video on the page, with only the shots that were matched to the robot."""
    with lock:
        done = [(j["name"], j["result"]["shots"]) for j in jobs.values() if j["status"] == "done"]
    videos = [(name, [s for s in shots if s.get("robot")]) for name, shots in done]
    return [v for v in videos if v[1]]


def all_together():
    """Every matched shot from every video, so settings filmed in different videos can be compared."""
    videos = matched_videos()
    if len(videos) < 2:
        return None
    shots = [s for _, video in videos for s in video]
    return dict(videos=len(videos), groups=summarize(shots), causes=explain(shots))


def delete_job(job):
    """Deletes a video and its results from this computer. The phone keeps its own copy."""
    with lock:
        before = job["status"]
        if before not in ("done", "error", "waiting") or job.get("copy") == "making":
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
            return self.reply(dict(jobs=shown, all=all_together(), settings=asdict(settings), log=info, url=self.server.phone_url,
                                   recording=phone.recording, wireless=phone.wireless, pair=phone.pair_note))
        if path == "/all.csv":
            return self.reply(to_csv(matched_videos()).encode(), "text/csv")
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
        m = re.fullmatch(r"/result/(\d+)/(paths\.jpg|shots\.csv|overlay\.json)", path)
        if m and m[1] in jobs:
            file = Path(jobs[m[1]]["path"]).parent / m[2]
            if file.exists():
                return self.reply(file.read_bytes(), FILE_TYPES[Path(m[2]).suffix])
        self.reply({"error": "not found"}, code=404)

    def do_POST(self):
        url = urlparse(self.path)
        try:
            size = int(self.headers.get("Content-Length", 0))
        except ValueError:
            size = -1
        if not 0 <= size <= MAX_UPLOAD:
            return self.reply({"error": "That file is too big."}, code=413)
        if url.path == "/api/video":
            return self.take_video(size, parse_qs(url.query).get("name", ["video"])[0])
        body = self.rfile.read(size)
        if url.path in ("/api/camera", "/api/record", "/api/finish", "/api/pair"):
            return self.use_phone(url.path, body)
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
            elif url.path != "/api/rerun":
                return self.reply({"error": "not found"}, code=404)
        except ShotError as e:
            return self.reply({"error": str(e)}, code=400)
        except (ValueError, KeyError, TypeError):
            return self.reply({"error": "Those values don't look right."}, code=400)
        # any of these changes the answer, so redo the newest video
        if jobs:
            newest = list(jobs.values())[-1]
            if newest["status"] in ("done", "error"):
                queue_job(newest)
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
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=watch_robot, daemon=True).start()
    print(f"Shot Lab is running.\n  On this computer: http://localhost:{args.port}\n  On the phone:     {server.phone_url}")
    if not args.no_browser:
        webbrowser.open(f"http://localhost:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
