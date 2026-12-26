"""Phone control against a fake adb. Run: python -m unittest (from this folder)"""
import re
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import cv2
import numpy as np

from phone import Phone, PhoneError, adb_env, pick_phone

HUB = "192.168.43.1:5555 device product:ControlHub model:Control_Hub_v1_0"
HUB_USB = "DQ12345 device usb:1-2 product:ControlHub model:Control_Hub_v1_0"
S25 = "R5CY000000 device usb:1-1 product:pa2q model:SM_S936U"
WIFI = "192.168.43.55:41234 device product:pa2q model:SM_S936U"


class FakeAdb:
    def __init__(self, focus="com.sec.android.app.camera/.Camera"):
        self.down = 0  # how many more commands fail
        self.files, self.focus, self.rolling, self.commands = {"old.mp4": 500}, focus, False, []

    def __call__(self, args, timeout=10):
        if self.down:
            self.down -= 1
            raise PhoneError("The phone didn't answer.")
        if args == ["devices", "-l"]:
            return "\n".join(["List of devices attached", HUB, HUB_USB, S25]).encode()
        assert args[:2] == ["-s", "R5CY000000"], args
        self.commands.append(args[2:])
        command = args[-1]
        if args[2] == "pull":
            Path(command).write_bytes(b"x" * self.files[args[3].rsplit("/", 1)[-1]])
        elif "screencap" in command:
            return cv2.imencode(".png", np.zeros((2340, 1080, 3), np.uint8))[1].tobytes()
        elif "dumpsys" in command:
            return f"mCurrentFocus=Window{{1 u0 {self.focus}}}".encode()
        elif "VOLUME" in command:
            self.rolling = not self.rolling
            if not self.rolling:
                self.files["new one.mp4"] = 100
        elif "stat" in command:
            out = "\n".join(f"{s} /sdcard/DCIM/Camera/{n}" for n, s in self.files.items())
            if 100 <= self.files.get("new one.mp4", 0) < 300:
                self.files["new one.mp4"] += 100  # still being written
            return out.encode()
        return b""


class PhoneTest(unittest.TestCase):
    def test_never_picks_the_control_hub(self):
        self.assertEqual(pick_phone("\n".join(["List", HUB, HUB_USB, S25])), "R5CY000000")
        self.assertEqual(pick_phone("\n".join(["List", HUB, WIFI])), "192.168.43.55:41234")
        self.assertIsNone(pick_phone("\n".join(["List", HUB, HUB_USB])))
        self.assertIsNone(pick_phone("List\n192.168.43.1:5555 device"))  # even if it doesn't say what it is

    def test_asks_to_allow_debugging(self):
        with self.assertRaisesRegex(PhoneError, "Allow"):
            pick_phone("List\nR5CY000000 unauthorized usb:1-1")

    def test_record_copies_the_finished_new_video(self):
        adb = FakeAdb()
        p = Phone(adb)
        p.start()
        p.start()  # a double click must not stop it again
        self.assertTrue(adb.rolling)
        with self.assertRaises(PhoneError):
            p.picture()
        self.assertTrue(p.stop())
        self.assertFalse(p.stop())
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(p.fetch(Path(d) / "v.mp4", pause=0), "new one.mp4")
            self.assertEqual((Path(d) / "v.mp4").stat().st_size, 300)

    def test_wifi_drop_does_not_lose_the_video(self):
        adb = FakeAdb()
        p = Phone(adb)
        p.start()
        adb.down = 1
        with self.assertRaises(PhoneError):
            p.stop()
        self.assertTrue(p.recording)  # the phone is still filming, so Stop has to work again
        p.stop()
        adb.down = 2
        with tempfile.TemporaryDirectory() as d:
            self.assertEqual(p.fetch(Path(d) / "v.mp4", pause=0), "new one.mp4")

    def test_says_so_when_nothing_was_filmed(self):
        p = Phone(FakeAdb())
        p.before = {"/sdcard/DCIM/Camera/old.mp4"}
        with self.assertRaisesRegex(PhoneError, "Slow motion"):
            p.fetch("unused", wait=0.05, pause=0.01)

    def test_other_apps_are_not_shown_or_pressed(self):
        adb = FakeAdb(focus="com.whatsapp/.Main")
        for action in (Phone(adb).picture, Phone(adb).start):
            with self.assertRaisesRegex(PhoneError, "camera app"):
                action()
        self.assertFalse(any("screencap" in c[-1] or "VOLUME" in c[-1] for c in adb.commands))

    def test_picture_can_be_turned(self):
        img = cv2.imdecode(np.frombuffer(Phone(FakeAdb()).picture(3), np.uint8), cv2.IMREAD_COLOR)
        self.assertGreater(img.shape[1], img.shape[0])


class WirelessAdb:
    """A phone with wireless debugging on. The text is laid out like the real adb 37 prints it."""

    def __init__(self):
        self.paired = self.connected = False
        self.scanned = None
        self.commands = []

    def __call__(self, args, timeout=10):
        self.commands.append(args)
        if args == ["mdns", "services"]:
            rows = ["List of discovered mdns services", "adb-R5CY000000-x1\t_adb-tls-connect._tcp\t192.168.43.55:41234"]
            if self.scanned:
                rows.append(f"{self.scanned[0]}\t_adb-tls-pairing._tcp\t192.168.43.55:37123")
            return "\n".join(rows + [""]).encode()
        if args[0] == "pair":
            if args[1:] != ["192.168.43.55:37123", (self.scanned or [0, "123456"])[1]]:
                return b"Failed: Wrong password or connection was dropped."
            self.paired = True
            return b"Successfully paired to 192.168.43.55:37123 [guid=adb-R5CY000000-x1]"
        if args[0] == "connect":
            self.connected = self.paired and args[1] == "192.168.43.55:41234"
            return b""
        if args == ["devices", "-l"]:
            return "\n".join(["List", HUB] + [WIFI] * self.connected).encode()
        return b""


class PairingTest(unittest.TestCase):
    def test_own_server_only_when_adb_cannot_find_phones(self):
        for text, port in ((b"ERROR: mdns daemon unavailable", "5038"), (b"mdns daemon version [adb discovery]", None)):
            adb_env.cache_clear()
            with mock.patch("phone.subprocess.run", return_value=SimpleNamespace(stdout=text)):
                self.assertEqual((adb_env("adb") or {}).get("ANDROID_ADB_SERVER_PORT"), port)
        adb_env.cache_clear()

    def test_scan_then_connect_by_itself(self):
        adb = WirelessAdb()
        p = Phone(adb)
        with self.assertRaisesRegex(PhoneError, "Connect phone"):
            p.serial()
        text = p.pair_code()
        adb.scanned = re.fullmatch(r"WIFI:T:ADB;S:(.+);P:(.+);;", text).groups()
        p.wait_for_scan(p.pairing or adb.scanned, pause=0.01)
        for _ in range(100):  # the page's own thread may have been the one to see it
            if "Paired" in p.pair_note:
                break
            time.sleep(0.05)
        self.assertEqual(p.serial(), "192.168.43.55:41234")
        self.assertTrue(p.wireless)
        self.assertFalse(any(a[0] == "connect" and a[1].startswith("192.168.43.1:") for a in adb.commands))

    def test_typed_code(self):
        adb = WirelessAdb()
        p = Phone(adb)
        with self.assertRaisesRegex(PhoneError, "address"):
            p.pair("192.168.43.55", "123456")
        with self.assertRaisesRegex(PhoneError, "new one"):
            p.pair("192.168.43.55:37123", "999999")
        p.pair("192.168.43.55:37123", "123456", "192.168.43.55:41234")
        self.assertEqual(p.serial(), "192.168.43.55:41234")


if __name__ == "__main__":
    unittest.main()
