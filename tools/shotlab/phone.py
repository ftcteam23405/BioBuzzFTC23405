"""Runs the phone's own camera app from the computer over WiFi (adb), so nobody has to touch the phone.

Other apps often can't use 240 fps on Samsung phones, so this presses record in the real camera app and copies the video.
"""
import functools
import os
import re
import secrets
import shutil
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np

FOLDER = "/sdcard/DCIM/Camera"
ROBOTS = ("192.168.43.1:", "192.168.49.1:")  # Control Hub, or a phone used as the robot controller
CAMERA_SHOWN = re.compile(r"mCurrentFocus=.*camera", re.I)


class PhoneError(Exception):
    """Something the person can fix. The message is shown on the page."""


class CameraClosed(PhoneError):
    pass


def find_adb():
    exe = "adb.exe" if os.name == "nt" else "adb"
    sdks = [os.environ.get("ANDROID_HOME"), os.environ.get("ANDROID_SDK_ROOT"),
            Path(os.environ.get("LOCALAPPDATA", "")) / "Android/Sdk", Path.home() / "Library/Android/sdk",
            Path.home() / "Android/Sdk"]
    for sdk in sdks:
        if sdk and (Path(sdk) / "platform-tools" / exe).exists():
            return str(Path(sdk) / "platform-tools" / exe)
    return shutil.which("adb")


@functools.lru_cache(maxsize=None)
def adb_env(adb):
    """Older adb (34 and before) can't find phones on the WiFi unless its server was started with a setting, and Android
    Studio usually has one running without it. Then Shot Lab gets its own server, so Android Studio's is left alone."""
    own = {**os.environ, "ANDROID_ADB_SERVER_PORT": "5038", "ADB_MDNS_OPENSCREEN": "1"}
    try:
        start_server(adb, None)
        out = subprocess.run([adb, "mdns", "check"], capture_output=True, timeout=20).stdout
        if b"unavailable" not in out:
            return None
        start_server(adb, own)
        return own
    except (OSError, subprocess.TimeoutExpired):
        return None


def start_server(adb, env):
    # no pipes: the server keeps running and could hold them open, which would look like adb hanging
    subprocess.run([adb, "start-server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=20, env=env)


def run_adb(args, timeout=10):
    adb = find_adb()
    if not adb:
        raise PhoneError("Couldn't find adb. It comes with Android Studio.")
    try:
        r = subprocess.run([adb, *args], capture_output=True, timeout=timeout, env=adb_env(adb))
    except (OSError, subprocess.TimeoutExpired):
        raise PhoneError("The phone stopped answering. Check that it's still on this WiFi.")
    if r.returncode:
        raise PhoneError("The phone didn't answer. Check that it's still on this WiFi.")
    return r.stdout


def pick_phone(listing):
    """The phone's serial from `adb devices -l`, None if there isn't one. The Control Hub shows up in the same list
    and must never be picked."""
    waiting = False
    for line in listing.splitlines()[1:]:
        parts = line.split()
        if len(parts) < 2 or parts[0].startswith(ROBOTS) or "Control_Hub" in line or "Driver_Hub" in line:
            continue
        if parts[1] == "device":
            return parts[0]
        waiting = waiting or parts[1] == "unauthorized"
    if waiting:
        raise PhoneError("Unlock the phone and tap Allow on the debugging question.")
    return None


class Phone:
    def __init__(self, adb=run_adb):
        self.adb = adb
        self.recording = False
        self.wireless = False
        self.busy = threading.Lock()  # one button press at a time
        self.before = set()
        self.address = None           # typed in by hand, for networks where the phone can't be found by itself
        self.searched = 0
        self.pairing = None           # (name, password) in the code on the page
        self.pair_note = ""

    # ---------------------------------------------------------------- connecting

    def nearby(self, kind):
        """Phones with wireless debugging on, as [(name, ip:port)]. kind: "pairing" or "connect"."""
        text = self.adb(["mdns", "services"]).decode(errors="replace")
        rows = [line.split("\t") for line in text.splitlines()]
        return [(r[0], r[2].strip()) for r in rows if len(r) == 3 and r[1].startswith(f"_adb-tls-{kind}._tcp")]

    def connect(self):
        """A paired phone gets a new port every time, so look for it again. Phones that were never paired refuse."""
        for address in {a for _, a in self.nearby("connect")} | ({self.address} if self.address else set()):
            if not address.startswith(ROBOTS):
                self.adb(["connect", address])

    def serial(self):
        found = pick_phone(self.adb(["devices", "-l"]).decode(errors="replace"))
        if not found and time.time() - self.searched > 4:
            self.searched = time.time()
            self.connect()
            found = pick_phone(self.adb(["devices", "-l"]).decode(errors="replace"))
        if not found:
            raise PhoneError("No phone yet. Turn on Wireless debugging on the phone, or press Connect phone if it's "
                             "the first time.")
        self.wireless = ":" in found or "_adb-tls" in found
        return found

    def pair_code(self):
        """Text for a QR code that the phone's Wireless debugging screen can scan. Pairs once it has been."""
        self.pairing = pair = ("shotlab-" + secrets.token_hex(4), secrets.token_hex(6))
        self.pair_note = "Waiting for the phone to scan the code."
        threading.Thread(target=self.wait_for_scan, args=(pair,), daemon=True).start()
        return f"WIFI:T:ADB;S:{pair[0]};P:{pair[1]};;"

    def wait_for_scan(self, pair, wait=180, pause=1.0):
        end = time.time() + wait
        while time.time() < end and self.pairing == pair:
            try:
                for name, address in self.nearby("pairing"):
                    if name == pair[0]:
                        return self.pair(address, pair[1])
            except PhoneError as e:
                self.pair_note = str(e)
                return
            time.sleep(pause)
        if self.pairing == pair:
            self.pair_note = "The phone wasn't found. Close this and try again, or type the numbers in below."

    def pair(self, address, code, connect_to=None):
        for a in filter(None, (address, connect_to)):
            if not re.fullmatch(r"\d{1,3}(\.\d{1,3}){3}:\d{1,5}", a) or a.startswith(ROBOTS):
                raise PhoneError("The address should look like 192.168.43.55:37123, with the number after the colon.")
        if not re.fullmatch(r"\w{6,}", code):
            raise PhoneError("The pairing code is the 6 digits on the phone.")
        self.pairing = None
        try:
            if b"Successfully paired" not in self.adb(["pair", address, code], timeout=20):
                raise PhoneError("")
        except PhoneError:
            raise PhoneError("Pairing didn't work. The code changes each time, so get a new one and try again.")
        self.address, self.searched = connect_to or self.address, 0
        self.pair_note = "Paired. The picture should show up in a few seconds."

    # ---------------------------------------------------------------- camera

    def run(self, *args, timeout=10):
        return self.adb(["-s", self.serial(), *args], timeout=timeout)

    def shell(self, command):
        return self.run("shell", command).decode(errors="replace")

    def need_camera(self):
        # also keeps anything else on the phone's screen from being shown
        if not CAMERA_SHOWN.search(self.shell("dumpsys window")):
            raise CameraClosed("The camera app isn't open on the phone. Press Open camera, then pick Slow motion.")

    def open_camera(self):
        self.shell("input keyevent KEYCODE_WAKEUP; am start -a android.media.action.STILL_IMAGE_CAMERA")

    def picture(self, turn=0):
        """What the camera app shows right now, as a jpeg. turn: quarter turns clockwise."""
        if self.recording:
            raise PhoneError("Recording")  # leave the phone alone so it doesn't drop frames
        self.need_camera()
        img = cv2.imdecode(np.frombuffer(self.run("exec-out", "screencap -p", timeout=20), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise PhoneError("Couldn't get a picture from the phone.")
        s = 1000 / max(img.shape[:2])
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA) if s < 1 else img
        img = np.ascontiguousarray(np.rot90(img, -turn))
        return cv2.imencode(".jpg", img)[1].tobytes()

    def videos(self):
        """name -> size of every finished-looking video in the camera folder."""
        found = {}
        for line in self.shell(f"stat -c '%s %n' {FOLDER}/*.mp4 2>/dev/null; true").splitlines():
            size, _, name = line.strip().partition(" ")
            if size.isdigit():
                found[name] = int(size)
        return found

    def press_record(self):
        # the volume button is record in Samsung's camera app unless that was changed in its settings
        self.shell("input keyevent KEYCODE_VOLUME_UP")

    def start(self):
        with self.busy:
            if self.recording:
                return
            self.need_camera()
            self.before = set(self.videos())
            self.press_record()
            self.recording = True

    def stop(self):
        """Returns False if it wasn't recording. If the WiFi drops it still counts as recording, so try again."""
        with self.busy:
            if not self.recording:
                return False
            try:
                self.need_camera()
                self.press_record()
            except CameraClosed:
                self.recording = False
                raise
            self.recording = False
            return True

    def fetch(self, target, wait=60, pause=1.0):
        """Copies the video that was just filmed. Waits until the phone has finished writing it."""
        last, end, dropped = {}, time.time() + wait, None
        while time.time() < end:
            try:
                new = {n: s for n, s in self.videos().items() if n not in self.before}
                for name, size in new.items():
                    if size and last.get(name) == size:
                        self.run("pull", name, str(target), timeout=900)
                        return name.rsplit("/", 1)[-1]
                last, dropped = new, None
            except PhoneError as e:
                dropped = e  # WiFi blip, keep trying
            time.sleep(pause)
        if dropped:
            raise PhoneError(f"{dropped} The video is still on the phone, so you can also send it with the code below.")
        raise PhoneError("No new video showed up. Check that the phone's camera is on Slow motion, and that its "
                         "volume buttons are set to record.")
