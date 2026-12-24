"""Runs the phone's own camera app from the computer over a USB cable (adb), so nobody has to touch the phone.

Other apps often can't use 240 fps on Samsung phones, so this presses record in the real camera app and copies the video.
"""
import os
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np

FOLDER = "/sdcard/DCIM/Camera"
CAMERA_SHOWN = re.compile(r"mCurrentFocus=.*camera", re.I)


class PhoneError(Exception):
    """Something the person can fix. The message is shown on the page."""


def find_adb():
    exe = "adb.exe" if os.name == "nt" else "adb"
    sdks = [os.environ.get("ANDROID_HOME"), os.environ.get("ANDROID_SDK_ROOT"),
            Path(os.environ.get("LOCALAPPDATA", "")) / "Android/Sdk", Path.home() / "Library/Android/sdk",
            Path.home() / "Android/Sdk"]
    for sdk in sdks:
        if sdk and (Path(sdk) / "platform-tools" / exe).exists():
            return str(Path(sdk) / "platform-tools" / exe)
    return shutil.which("adb")


def run_adb(args, timeout=10):
    adb = find_adb()
    if not adb:
        raise PhoneError("Couldn't find adb. It comes with Android Studio.")
    try:
        r = subprocess.run([adb, *args], capture_output=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired):
        raise PhoneError("The phone stopped answering. Unplug it and plug it back in.")
    if r.returncode:
        raise PhoneError("The phone didn't answer. Check the USB cable.")
    return r.stdout


def pick_phone(listing):
    """The phone's serial from `adb devices -l`. The Control Hub shows up there too and must never be picked."""
    waiting = False
    for line in listing.splitlines()[1:]:
        parts = line.split()
        if len(parts) < 2 or ":" in parts[0] or "Control_Hub" in line or "Driver_Hub" in line:
            continue  # an ip:port is something on WiFi, like the robot
        if parts[1] == "device":
            return parts[0]
        waiting = waiting or parts[1] == "unauthorized"
    if waiting:
        raise PhoneError("Unlock the phone and tap Allow on the USB debugging question.")
    raise PhoneError("Plug the phone into this computer with USB debugging turned on.")


class Phone:
    def __init__(self, adb=run_adb):
        self.adb = adb
        self.recording = False
        self.busy = threading.Lock()  # one button press at a time
        self.before = set()

    def run(self, *args, timeout=10):
        serial = pick_phone(self.adb(["devices", "-l"]).decode(errors="replace"))
        return self.adb(["-s", serial, *args], timeout=timeout)

    def shell(self, command):
        return self.run("shell", command).decode(errors="replace")

    def need_camera(self):
        # also keeps anything else on the phone's screen from being shown
        if not CAMERA_SHOWN.search(self.shell("dumpsys window")):
            raise PhoneError("The camera app isn't open on the phone. Press Open camera, then pick Slow motion.")

    def open_camera(self):
        self.shell("input keyevent KEYCODE_WAKEUP; am start -a android.media.action.STILL_IMAGE_CAMERA")

    def picture(self, turn=0):
        """What the camera app shows right now, as a jpeg. turn: quarter turns clockwise."""
        if self.recording:
            raise PhoneError("Recording")  # leave the phone alone so it doesn't drop frames
        self.need_camera()
        img = cv2.imdecode(np.frombuffer(self.run("exec-out", "screencap -p"), np.uint8), cv2.IMREAD_COLOR)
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
        """Returns False if it wasn't recording."""
        with self.busy:
            if not self.recording:
                return False
            try:
                self.need_camera()
                self.press_record()
            finally:
                self.recording = False
            return True

    def fetch(self, target, wait=30, pause=1.0):
        """Copies the video that was just filmed. Waits until the phone has finished writing it."""
        last, end = {}, time.time() + wait
        while time.time() < end:
            new = {n: s for n, s in self.videos().items() if n not in self.before}
            for name, size in new.items():
                if size and last.get(name) == size:
                    self.run("pull", name, str(target), timeout=300)
                    return name.rsplit("/", 1)[-1]
            last = new
            time.sleep(pause)
        raise PhoneError("No new video showed up. Check that the phone's camera is on Slow motion, and that its "
                         "volume buttons are set to record.")
