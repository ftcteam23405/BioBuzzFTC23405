"""Copies the robot's logs to this computer and on to GitHub while its window is open. See README.md.

    python robotlogs.py setup <repo url>    once per computer, and after changing this file
    python robotlogs.py                     start. Close the window to stop
"""
import json
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

REPO = Path(os.environ.get("ROBOTLOGS_DIR", Path.home() / "RobotLogs"))
LOGS = REPO / "logs"  # one flat folder, so logs from different days can be picked together in AdvantageScope
INFO = REPO / "info"  # one small .json per log: what it was, your note, and its videos (tools/shotlab adds those)
PULLED = REPO / ".git" / "robotlogs-pulled.json"  # name -> size, so a log you delete doesn't come back

HUB = os.environ.get("ROBOTLOGS_HUB", "192.168.43.1:5555")
HUB_FOLDER = "/sdcard/FIRST/robotlogs"
STILL_WRITING_S = 5  # a log changed more recently than this means an opmode is running

CHECK_ROBOT_S = 10
CHECK_GITHUB_S = 600  # for logs from other computers, new logs here upload right away
RETRY_UPLOAD_S = 120
RETRY_COPY_S = 600  # for a log that wouldn't copy. new logs don't wait for it

NAME = re.compile(r"[A-Za-z0-9_.-]+\.wpilog")


# ---------- helpers ----------

def run(*args, timeout=120):
    """Runs a command and returns what it printed. Raises RuntimeError with its message if it fails."""
    env = {**os.environ, "GIT_LFS_SKIP_SMUDGE": "1", "GIT_TERMINAL_PROMPT": "0"}
    try:
        done = subprocess.run([str(a) for a in args], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=timeout, env=env)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"{Path(str(args[0])).name} took too long") from None
    out = done.stdout.decode("utf-8", "replace").strip()
    if done.returncode != 0:
        raise RuntimeError(done.stderr.decode("utf-8", "replace").strip() or out or f"{args[0]} failed")
    return out


def git(*args, timeout=120):
    return run("git", "-C", REPO, *args, timeout=timeout)


def reachable(host, port):
    try:
        socket.create_connection((host, int(port)), timeout=1.5).close()
        return True
    except OSError:
        return False


def status(text):
    print(f"\n{datetime.now():%H:%M}  {text}", flush=True)


def read_json(path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return default


def write_json(path, data):
    part = path.with_suffix(".part")
    part.write_text(json.dumps(data, indent=1) + "\n", encoding="utf-8")
    part.replace(path)


# ---------- robot -> this computer ----------

def find_adb():
    # Android Studio's own copy first: two different adb versions keep restarting each other
    sdk = os.environ.get("ANDROID_HOME") or Path(os.environ.get("LOCALAPPDATA", Path.home())) / "Android" / "Sdk"
    exe = Path(sdk) / "platform-tools" / ("adb.exe" if os.name == "nt" else "adb")
    return str(exe) if exe.exists() else shutil.which("adb")


def find_robot(adb):
    """The adb name of a connected device that has robot logs (USB or WiFi), or None."""
    def devices():
        rows = [line.split() for line in run(adb, "devices").splitlines()[1:]]
        return [r[0] for r in rows if len(r) == 2 and r[1] == "device"]

    found = devices()
    if HUB not in found and reachable(*HUB.split(":")):
        run(adb, "connect", HUB, timeout=15)
        found = devices()
    for device in found:
        try:
            if "yes" in run(adb, "-s", device, "shell", f"[ -d {HUB_FOLDER} ] && echo yes || echo no", timeout=15):
                return device
        except RuntimeError:
            pass  # went away, or isn't a robot
    return None


retry_copy = {}  # name of a log that wouldn't copy -> when to try it again


def pull(adb):
    """Copies logs this computer doesn't have yet. Returns how many. A log that fails doesn't stop the others."""
    device = find_robot(adb)
    if device is None:
        return 0
    listing = run(adb, "-s", device, "shell",
                  f"cd {HUB_FOLDER} && date '+%s %z' && stat -c '%s %Y %n' *.wpilog 2>/dev/null || true").split("\n")
    robot_now, zone = listing[0].split()
    robot_now = int(robot_now)
    logs = []
    for line in listing[1:]:
        size, changed, name = line.strip().split(" ", 2)
        if not NAME.fullmatch(name):
            continue
        if 0 <= robot_now - int(changed) < STILL_WRITING_S:
            return 0  # opmode running: leave the hub and its WiFi alone, get everything once it stops
        logs.append((name, int(size)))

    pulled = read_json(PULLED, {})
    count = 0
    logs.sort(reverse=True)  # newest first, in case the robot gets turned off
    logs.sort(key=lambda log: log[0] in retry_copy)  # and the ones that failed before last
    for name, size in logs:
        if pulled.get(name) == size or time.time() < retry_copy.get(name, 0):
            continue
        status(f"Copying {name} from the robot")
        part = REPO / ".git" / "robotlogs-pull.part"
        try:
            run(adb, "-s", device, "pull", f"{HUB_FOLDER}/{name}", part, timeout=600)
            if part.stat().st_size != size:
                continue  # it changed while copying, next time
            part.replace(LOGS / name)
            describe(name, zone)
        except (RuntimeError, OSError) as e:
            if find_robot(adb) != device:
                return count  # disconnected, so it isn't this log's fault
            if "yes" not in run(adb, "-s", device, "shell", f"[ -e {HUB_FOLDER}/{name} ] && echo yes || echo no"):
                continue  # the robot deletes its oldest logs to make room
            retry_copy[name] = time.time() + RETRY_COPY_S
            status(f"Couldn't copy {name}, trying again in {RETRY_COPY_S // 60} minutes. {e}")
            continue
        retry_copy.pop(name, None)
        pulled[name] = size
        write_json(PULLED, pulled)
        count += 1
    fill_started(zone)
    return count


# ---------- what each log was ----------

def read_log(path):
    """Yields (seconds, name, type, bytes) from a .wpilog. Stops quietly where a log was cut off by a power loss."""
    data = path.read_bytes()
    if len(data) < 12 or data[:6] != b"WPILOG":
        return
    pos = 12 + struct.unpack_from("<I", data, 8)[0]
    entries = {}
    while pos < len(data):
        bits = data[pos]
        lengths = (bits & 3) + 1, (bits >> 2 & 3) + 1, (bits >> 4 & 7) + 1
        pos += 1
        fields = []
        for length in lengths:
            fields.append(int.from_bytes(data[pos:pos + length], "little"))
            pos += length
        entry, size, micros = fields
        value = data[pos:pos + size]
        pos += size
        if pos > len(data):
            return
        if entry != 0:
            if entry in entries:
                yield (micros / 1e6, *entries[entry], value)
        elif value[:1] == b"\0":  # start of a new entry: id, name, type
            n = struct.unpack_from("<I", value, 5)[0]
            t = struct.unpack_from("<I", value, 9 + n)[0]
            entries[struct.unpack_from("<I", value, 1)[0]] = (value[9:9 + n].decode(), value[13 + n:13 + n + t].decode())


def downloaded(name):
    """False if the log isn't on this computer, or is only the few lines of text git keeps until LFS gets it."""
    try:
        with open(LOGS / name, "rb") as log:
            return log.read(6) == b"WPILOG"
    except OSError:
        return False


def describe(name, zone):
    """Writes info/<log>.json. Keeps the note and the Shot Lab videos if there already are any.
    zone = the robot's time zone, like "-0600". Logs are named in it, and it can differ from this computer's."""
    path = INFO / (name[:-len(".wpilog")] + ".json")
    if path.exists() and not downloaded(name):
        return
    texts, battery, match = {}, [], None
    started, enabled_at, last, ran = None, None, 0, 0
    try:
        for seconds, key, kind, value in read_log(LOGS / name):
            last = seconds
            if kind == "string" and key.startswith("Info/"):
                texts[key[5:]] = value.decode("utf-8", "replace")
            elif key == "Info/Match":
                match = int(struct.unpack("<d", value)[0])
            elif key == "Robot/BatteryVolts":
                volts = struct.unpack("<d", value)[0]
                if volts > 1:  # 0 until the first reading
                    battery.append(volts)
            elif key == "DS:enabled":
                if value[0]:
                    enabled_at = seconds
                    if started is None:
                        started = seconds
                elif enabled_at is not None:
                    ran += seconds - enabled_at
                    enabled_at = None
    except (ValueError, IndexError, struct.error, MemoryError):
        pass  # damaged log. list it with whatever was readable
    if enabled_at is not None:
        ran += last - enabled_at
    # newer logs say their own time zone
    offset = re.search(r"[+-]\d{4}$", texts.get("Started", "")) or re.fullmatch(r"[+-]\d{4}", zone)
    if started is not None:
        created = when(name)
        if created and offset:
            created = datetime.strptime(f"{created:%Y%m%d%H%M%S}{offset[0]}", "%Y%m%d%H%M%S%z")
            started = round((created.timestamp() + started) * 1000)
        else:
            started = None
    before = read_json(path, {})
    write_json(path, {
        "opmode": texts.get("OpMode", ""),
        "alliance": texts.get("Alliance", ""),
        "match": match,
        # when Start was pressed, in unix ms. Shot Lab finds a video's log with it. up to 1 s early, because the
        # name of the log has no fractions of a second
        "started": started,
        "ran_seconds": round(ran),
        "battery_start": round(battery[0], 1) if battery else None,
        "battery_lowest": round(min(battery), 1) if battery else None,
        "code": texts.get("Code", ""),
        "note": before.get("note", ""),
        "shot_lab": before.get("shot_lab", []),
    })


def fill_started(zone):
    """Logs described before "started" existed don't have it. Adds it to the ones that are on this computer."""
    for name, info in all_logs():
        if "started" not in info and downloaded(name + ".wpilog"):
            describe(name + ".wpilog", zone)


def all_logs():
    """[(name without .wpilog, info)], newest first."""
    return [(p.stem, read_json(p, {})) for p in sorted(INFO.glob("*.json"), reverse=True)]


def when(name):
    try:
        return datetime.strptime(name[:19], "%Y-%m-%d_%H-%M-%S")
    except ValueError:
        return None


def ran_for(info):
    seconds = info.get("ran_seconds") or 0
    return f"{seconds // 60}:{seconds % 60:02}" if seconds else "init only"


def write_index(skip=()):
    """README.md of the log repo: every log, newest first, one table per day. skip = names without .wpilog."""
    lines = ["# Robot logs", "", "Written by `tools/robotlogs` in the robot code repo, so edits here get replaced.",
             "To add a note, open **Robot logs** on your desktop."]
    day = None
    for name, info in all_logs():
        if name in skip:
            continue
        t = when(name)
        this_day = f"{t:%A, %B} {t.day}, {t.year}" if t else "Unknown date"
        if this_day != day:
            day = this_day
            lines += ["", f"## {day}", "", "| Time | Op mode | Alliance | Match | Ran | Battery (start, lowest) | Code | "
                      "Shot Lab video | Note |", "|---|---|---|---|---|---|---|---|---|"]
        volts = f"{info['battery_start']} V, {info['battery_lowest']} V" if info.get("battery_start") else ""
        cells = [f"[{t:%H:%M:%S}](logs/{name}.wpilog)" if t else f"[{name}](logs/{name}.wpilog)",
                 info.get("opmode"), info.get("alliance"), info.get("match"), ran_for(info), volts,
                 info.get("code"), ", ".join(info.get("shot_lab") or []), info.get("note")]
        lines.append("| " + " | ".join(str(c or "").replace("|", "\\|") for c in cells) + " |")
    (REPO / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------- this computer -> GitHub ----------

def merging():
    return (REPO / ".git" / "MERGE_HEAD").exists()


def commit(message):
    git("add", "-A", timeout=1800)  # reads every new log, which can be gigabytes the first time
    if git("status", "--porcelain") or merging():
        git("commit", "-m", message)


def pending():
    return bool(git("status", "--porcelain")) or git("rev-list", "--count", "@{u}..HEAD") != "0"


def github_reachable():
    host = re.search(r"(?:@|://)(?:[^@/]*@)?([^/:]+)", git("remote", "get-url", "origin"))
    return host is None or reachable(host[1], 443)


def keep_typed(base):
    """The merge can drop a note or a Shot Lab video that another computer added to the same log. Puts it back.
    base = the last commit both computers had, which tells what was added from what was removed."""
    def at(commit, name):
        try:
            return json.loads(git("show", f"{commit}:{name}"))
        except RuntimeError:
            return {}  # the log wasn't there yet

    for name in git("diff", "--name-only", "--diff-filter=M", "@{u}", "--", "info").splitlines():
        ours, theirs, old = read_json(REPO / name, {}), at("@{u}", name), at(base, name)
        kept = dict(ours)
        for key, empty in (("note", ""), ("shot_lab", [])):
            mine, other, was = (info.get(key) or empty for info in (ours, theirs, old))
            if mine == was:
                kept[key] = other
            elif other != was and key == "shot_lab":
                kept[key] = mine + [video for video in other if video not in mine]
        if kept != ours:
            write_json(REPO / name, kept)


def send_logs():
    """Sends the staged logs' data to GitHub. Returns {name without .wpilog: why} for the ones it wouldn't take."""
    paths = git("diff", "--cached", "--name-only", "--diff-filter=AM", "@{u}", "--", "logs").splitlines()
    # what git itself stores for a log is a few lines of text, with the LFS id in it
    ids = {path: re.search(r"sha256:(\w+)", git("show", f":{path}"))[1] for path in paths}

    def send(some):
        git("lfs", "push", "--object-id", "origin", *(ids[path] for path in some), timeout=3600)

    refused = {}
    for i in range(0, len(paths), 100):  # Windows limits how long a command can be
        group = paths[i:i + 100]
        try:
            send(group)
        except RuntimeError:  # find out which. the ones that made it aren't sent twice
            for path in group:
                try:
                    send([path])
                except RuntimeError as e:
                    if not github_reachable():
                        raise
                    refused[Path(path).stem] = str(e)
    return refused


def upload():
    """Sends everything new to GitHub, and gets what other computers sent. Returns the logs GitHub refused, and why."""
    commit("Add robot logs")
    git("fetch", timeout=300)
    base = git("merge-base", "HEAD", "@{u}")
    try:
        # if two computers changed the same note or the index, keep ours. the logs themselves can't conflict
        git("merge", "--no-edit", "-X", "ours", "@{u}", timeout=300)
    except RuntimeError:
        if not merging():
            raise
        # one computer deleted a log and another changed its note. git keeps the note, the loop below removes it
        commit("Merge logs from another computer")
    keep_typed(base)
    git("lfs", "pull", timeout=3600)
    for info in INFO.glob("*.json"):
        if not (LOGS / (info.stem + ".wpilog")).exists():
            info.unlink()  # you deleted the log
    commit("Update the list of logs")

    # GitHub turns down a whole push if one log in it is missing. so undo the commits (the files stay as they are),
    # send the logs first, and commit only the ones that made it. the rest get another try next time
    git("reset", "--soft", "@{u}")
    refused = send_logs()
    for name in refused:
        git("reset", "-q", "--", f"logs/{name}.wpilog", f"info/{name}.json")
    write_index(skip=refused)
    git("add", "README.md")
    if git("diff", "--cached", "--name-only"):
        git("commit", "-m", "Add robot logs")
        git("push", timeout=3600)
    return refused


# ---------- commands ----------

def clear_locks():
    """Closing the window can stop git halfway, and it leaves files behind that block it from then on."""
    for lock in [*(REPO / ".git").glob("*.lock"), *(REPO / ".git" / "refs").rglob("*.lock")]:
        lock.unlink()


def sync():
    """Runs next to the window's list of logs until the window is closed."""
    next_upload = 0
    problem = None
    refused = {}
    while True:
        try:
            adb = find_adb()
            if adb is None:
                raise RuntimeError("can't find adb, install Android Studio")
            count = pull(adb)
            if count:
                status(f"Copied {count} new log{'s' * (count > 1)} from the robot. Press Enter to see the list.")
                next_upload = 0
                refused = {}  # so it says again how the upload went
            problem = None
        except Exception as e:
            if str(e) != problem:  # once, not every 10 seconds
                problem = str(e)
                status(f"Couldn't get logs from the robot: {problem}")

        try:
            new = pending()
            if (new and time.time() >= next_upload or time.time() >= next_upload + CHECK_GITHUB_S) and github_reachable():
                next_upload = time.time() + RETRY_UPLOAD_S  # only matters if this one fails
                before, refused = refused, upload()
                if not refused:
                    next_upload = time.time()
                    if new:
                        status("Everything is on GitHub")
                elif refused.keys() != before.keys():  # once, not every 2 minutes
                    status("GitHub didn't take these logs. They're safe on this computer, and it keeps trying. "
                           "Everything else is on GitHub.")
                    for name, why in refused.items():
                        print(f"  {name}: {why}")
        except Exception as e:
            status(f"Upload failed, trying again in {RETRY_UPLOAD_S // 60} minutes. Logs are safe on this computer. {e}")
        time.sleep(CHECK_ROBOT_S)


def window():
    only_one = socket.socket()
    try:
        only_one.bind(("127.0.0.1", 47235))
    except OSError:
        input("Robot logs is already running in another window. Press Enter to close this one.")
        return
    clear_locks()
    threading.Thread(target=sync, daemon=True).start()

    print("Copying logs from the robot and uploading them to GitHub while this window is open. Close it to stop.")
    while True:
        print(f"\nLogs are in {LOGS}\n")
        logs = all_logs()[:20]
        for i, (name, info) in enumerate(logs, 1):
            t = when(name)
            videos = ", ".join(info.get("shot_lab") or [])
            print(f"{i:3}  {f'{t:%a %b %d %H:%M}' if t else name:17} {info.get('opmode', '')[:24]:24} "
                  f"{info.get('alliance', ''):5} {ran_for(info):>9}  {info.get('note', '')}"
                  + (f"  [Shot Lab video: {videos}]" if videos else ""))
        if not logs:
            print("No logs yet. Connect to the robot's WiFi or plug it in.")
        print("\nTo add a note, type a log's number and the note, like  1 new turret P   (Enter = refresh)")
        try:
            typed = input().strip()
        except (EOFError, KeyboardInterrupt):
            return
        number, _, note = typed.partition(" ")
        if number.isdigit() and 1 <= int(number) <= len(logs) and note:
            path = INFO / (logs[int(number) - 1][0] + ".json")
            try:
                write_json(path, {**read_json(path, {}), "note": note.strip()})
            except OSError as e:
                print(f"Couldn't save the note, try again. {e}")
        elif typed:
            print("Didn't get that. Type the log's number, a space, then the note.")


def remove_background_copy():
    """The first version started with Windows and ran with no window. Stops it and takes it out of the startup list."""
    script = ("Get-CimInstance Win32_Process | "
              "Where-Object { $_.Name -like 'python*' -and $_.CommandLine -like '*robotlogs.py*watch*' } | "
              "ForEach-Object { taskkill /T /F /PID $_.ProcessId | Out-Null }; "
              "$link = Join-Path (New-Object -ComObject WScript.Shell).SpecialFolders.Item('Startup') 'Robot logs sync.lnk'; "
              "if (Test-Path $link) { Remove-Item $link -ErrorAction Stop }")
    subprocess.run(["powershell", "-NoProfile", "-Command", script], check=True)


def shortcut(folder, name, target, arguments):
    script = ("$s = New-Object -ComObject WScript.Shell; "
              "$l = $s.CreateShortcut((Join-Path $s.SpecialFolders.Item($env:RL_FOLDER) ($env:RL_NAME + '.lnk'))); "
              "$l.TargetPath = $env:RL_TARGET; $l.Arguments = $env:RL_ARGS; $l.Save()")
    subprocess.run(["powershell", "-NoProfile", "-Command", script], check=True,
                   env={**os.environ, "RL_FOLDER": folder, "RL_NAME": name, "RL_TARGET": str(target), "RL_ARGS": arguments})


def setup(url):
    for tool, link in (("git", "https://git-scm.com"), ("git-lfs", "https://git-lfs.com")):
        try:
            run(*(["git", "lfs", "version"] if tool == "git-lfs" else ["git", "--version"]))
        except (RuntimeError, OSError):
            sys.exit(f"Install {tool} first: {link}")
    if find_adb() is None:
        sys.exit("Can't find adb. Open Android Studio > SDK Manager > SDK Tools and install Platform-Tools.")

    if os.name == "nt":
        remove_background_copy()
    if (REPO / ".git").exists():
        clear_locks()
    else:
        # not run(), so git can ask you to sign in
        subprocess.run(["git", "clone", url, str(REPO)], check=True)
    git("lfs", "install", "--local")
    try:
        git("config", "user.name")
        git("config", "user.email")
    except RuntimeError:
        git("config", "user.name", "Robot logs")
        git("config", "user.email", "robotlogs@localhost")
    try:
        git("rev-parse", "HEAD")
    except RuntimeError:  # brand new repo with nothing in it
        git("checkout", "-B", "main")
        git("commit", "--allow-empty", "-m", "Start the log repository")
        git("push", "-u", "origin", "main")
    LOGS.mkdir(exist_ok=True)
    INFO.mkdir(exist_ok=True)
    (REPO / ".gitattributes").write_text("*.wpilog filter=lfs diff=lfs merge=lfs -text\n", encoding="utf-8")
    (REPO / ".gitignore").write_text("*.part\n", encoding="utf-8")
    upload()  # finds sign-in and permission problems now, not at the field

    if os.name == "nt":
        # a copy, so switching branches in the code repo can't break it
        home = Path(os.environ["LOCALAPPDATA"]) / "RobotLogs"
        home.mkdir(exist_ok=True)
        script = home / "robotlogs.py"
        if Path(__file__).resolve() != script.resolve():
            shutil.copyfile(__file__, script)
        python = Path(sys.executable).with_name("python.exe")
        shortcut("Desktop", "Robot logs", python, f'"{script}"')
        print('Done. Open "Robot logs" on your desktop to start, and close its window to stop. '
              "Nothing runs in the background.")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "setup":
        setup(sys.argv[2])
    elif not (REPO / ".git").exists():
        sys.exit("Not set up on this computer yet: python robotlogs.py setup <repo url>")
    elif len(sys.argv) == 1:
        window()
    else:
        sys.exit(__doc__)
