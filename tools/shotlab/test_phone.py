"""Phone control against a fake adb. Run: python -m unittest (from this folder)"""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from phone import Phone, PhoneError, pick_phone

HUB = "192.168.43.1:5555 device product:ControlHub model:Control_Hub_v1_0"
HUB_USB = "DQ12345 device usb:1-2 product:ControlHub model:Control_Hub_v1_0"
S25 = "R5CY000000 device usb:1-1 product:pa2q model:SM_S936U"


class FakeAdb:
    def __init__(self, focus="com.sec.android.app.camera/.Camera"):
        self.files, self.focus, self.rolling, self.commands = {"old.mp4": 500}, focus, False, []

    def __call__(self, args, timeout=10):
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
        with self.assertRaises(PhoneError):
            pick_phone("\n".join(["List", HUB, HUB_USB]))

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


if __name__ == "__main__":
    unittest.main()
