"""Runs the whole path with a fake robot and a real git + LFS repository in a temp folder.  python -m unittest"""
import os
import shutil
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

import robotlogs as rl


def record(entry, micros, value):
    return b"\x7f" + struct.pack("<IIQ", entry, len(value), micros) + value


def log_bytes(battery=(0.0, 13.1, 11.8)):
    out = b"WPILOG" + struct.pack("<HI", 0x0100, 0)
    names = {1: ("Info/OpMode", "string"), 2: ("Info/Alliance", "string"), 3: ("Info/Code", "string"),
             4: ("DS:enabled", "boolean"), 5: ("Robot/BatteryVolts", "double"), 6: ("Info/Match", "double")}
    for i, (name, kind) in names.items():
        out += record(0, 0, b"\0" + struct.pack("<II", i, len(name)) + name.encode()
                      + struct.pack("<I", len(kind)) + kind.encode() + struct.pack("<I", 0))
    out += record(1, 0, b"Teleop") + record(2, 0, b"RED") + record(3, 0, b"lt abc1234") + record(4, 0, b"\0")
    out += record(6, 0, struct.pack("<d", 12))
    out += record(4, 5_000_000, b"\1")
    for i, volts in enumerate(battery):
        out += record(5, 6_000_000 + i, struct.pack("<d", volts))
    return out + record(4, 130_000_000, b"\0")


class RobotLogsTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir, ignore_errors=True)
        self.robot = {}  # name -> (bytes, seconds since it changed)
        self.connected = True
        self.real_run = rl.run
        rl.run = self.run_with_fake_adb
        self.addCleanup(setattr, rl, "run", self.real_run)
        for name, value in (("HUB", "127.0.0.1:1"), ("find_adb", lambda: "adb")):
            self.addCleanup(setattr, rl, name, getattr(rl, name))
            setattr(rl, name, value)

        self.remote = self.dir / "remote.git"
        seed = self.dir / "seed"
        for command in (["init", "-q", "--bare", "-b", "main", self.remote], ["clone", "-q", self.remote, seed]):
            subprocess.run(["git", *map(str, command)], check=True, stderr=subprocess.DEVNULL)
        for command in (["checkout", "-q", "-b", "main"],
                        ["-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "--allow-empty", "-m", "start"],
                        ["push", "-q", "origin", "main"]):
            subprocess.run(["git", "-C", str(seed), *command], check=True)

    def run_with_fake_adb(self, *args, **options):
        if args[0] != "adb":
            return self.real_run(*args, **options)
        if args[1] == "devices":
            return "List of devices attached\n" + ("hub\tdevice\nphone\tunauthorized" if self.connected else "")
        if args[3] == "pull":
            Path(args[5]).write_bytes(self.robot[args[4].rsplit("/", 1)[1]][0])
            return ""
        if "echo yes" in args[4]:
            return "yes"
        now = 1_000_000
        return "\r\n".join([str(now)] + [f"{len(data)} {now - age} {n}" for n, (data, age) in self.robot.items()])

    def computer(self, name):
        """Switches to another computer, setting it up the first time."""
        rl.REPO = self.dir / name
        rl.LOGS, rl.INFO = rl.REPO / "logs", rl.REPO / "info"
        rl.PULLED = rl.REPO / ".git" / "pulled.json"
        if not rl.REPO.exists():
            windows = os.name
            os.name = "posix" if windows == "nt" else windows  # no shortcuts or background process from a test
            try:
                rl.setup(str(self.remote))
            finally:
                os.name = windows

    def on_github(self, path):
        return subprocess.run(["git", "-C", str(self.remote), "show", f"main:{path}"], capture_output=True).stdout.decode()

    def test_robot_to_github(self):
        self.computer("a")
        name = "2026-12-24_15-42-07_Teleop_RED_Match12.wpilog"
        self.robot[name] = (log_bytes(), 60)
        self.assertEqual(rl.pull("adb"), 1)
        self.assertEqual(rl.pull("adb"), 0)
        self.assertTrue(rl.pending())
        rl.upload()
        self.assertFalse(rl.pending())

        self.assertIn("git-lfs", self.on_github(f"logs/{name}"))
        index = self.on_github("README.md")
        self.assertIn("## Thursday, December 24, 2026", index)
        self.assertIn(f"| [15:42:07](logs/{name}) | Teleop | RED | 12 | 2:05 | 13.1 V, 11.8 V | lt abc1234 |  |", index)

    def test_setup_with_an_empty_repository(self):
        self.remote = self.dir / "empty.git"
        subprocess.run(["git", "init", "-q", "--bare", "-b", "main", str(self.remote)], check=True)
        self.computer("a")
        self.assertIn("# Robot logs", self.on_github("README.md"))

    def test_waits_while_an_opmode_is_running(self):
        self.computer("a")
        self.robot["2026-12-24_15-00-00_Auto_RED.wpilog"] = (log_bytes(), 600)
        self.robot["2026-12-24_15-10-00_Teleop_RED.wpilog"] = (log_bytes(), 1)
        self.assertEqual(rl.pull("adb"), 0)
        self.robot["2026-12-24_15-10-00_Teleop_RED.wpilog"] = (log_bytes(), 30)
        self.assertEqual(rl.pull("adb"), 2)

    def test_two_computers_and_notes(self):
        self.robot["2026-12-24_15-00-00_Auto_RED.wpilog"] = (log_bytes(), 60)
        self.computer("a")
        self.computer("b")
        self.computer("a")
        rl.pull("adb")
        rl.upload()
        self.computer("b")  # has the same log and one more, and never heard about a's
        self.robot["2026-12-25_10-00-00_Teleop_BLUE.wpilog"] = (log_bytes(), 60)
        rl.pull("adb")
        path = rl.INFO / "2026-12-24_15-00-00_Auto_RED.json"
        rl.write_json(path, {**rl.read_json(path, {}), "note": "new turret P | 2nd try"})
        rl.upload()
        self.computer("a")
        rl.upload()
        self.assertEqual(len(rl.all_logs()), 2)
        self.assertEqual((rl.LOGS / "2026-12-25_10-00-00_Teleop_BLUE.wpilog").read_bytes(), log_bytes())
        self.assertIn("new turret P \\| 2nd try", self.on_github("README.md"))

    def test_blank_note_does_not_replace_a_typed_one(self):
        name = "2026-12-24_15-00-00_Auto_RED"
        self.robot[name + ".wpilog"] = (log_bytes(), 60)
        self.computer("a")
        self.computer("b")
        self.computer("a")
        rl.pull("adb")
        path = rl.INFO / (name + ".json")
        rl.write_json(path, {**rl.read_json(path, {}), "note": "new turret P"})
        rl.upload()
        self.computer("b")  # copies the same log before it hears about the note
        rl.pull("adb")
        rl.upload()
        self.assertIn("new turret P", self.on_github(f"info/{name}.json"))
        self.assertIn("new turret P", self.on_github("README.md"))

    def test_deleted_on_one_computer_and_noted_on_another(self):
        name = "2026-12-24_15-00-00_Auto_RED"
        self.robot[name + ".wpilog"] = (log_bytes(), 60)
        self.computer("a")
        rl.pull("adb")
        rl.upload()
        self.computer("b")
        self.computer("a")
        (rl.LOGS / (name + ".wpilog")).unlink()
        rl.upload()
        self.computer("b")
        path = rl.INFO / (name + ".json")
        rl.write_json(path, {**rl.read_json(path, {}), "note": "bad run"})
        self.robot = {"2026-12-25_10-00-00_Teleop_BLUE.wpilog": (log_bytes(), 60)}
        rl.pull("adb")
        rl.upload()
        self.assertFalse(rl.pending())
        self.assertIn("Teleop", self.on_github("README.md"))
        self.assertNotIn("Auto", self.on_github("README.md"))

    def test_closed_in_the_middle_of_an_upload(self):
        self.computer("a")
        self.robot["2026-12-24_15-00-00_Auto_RED.wpilog"] = (log_bytes(), 60)
        rl.pull("adb")
        for lock in ("index.lock", "refs/remotes/origin/main.lock"):
            (rl.REPO / ".git" / lock).touch()
        with self.assertRaises(RuntimeError):
            rl.upload()
        rl.clear_locks()
        rl.upload()
        self.assertIn("Auto_RED", self.on_github("README.md"))

    def test_deleted_log_stays_deleted(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Auto_RED.wpilog"
        self.robot[name] = (log_bytes(), 60)
        rl.pull("adb")
        rl.upload()
        (rl.LOGS / name).unlink()
        rl.upload()
        self.assertEqual(rl.pull("adb"), 0)
        self.assertEqual(self.on_github(f"logs/{name}"), "")
        self.assertNotIn("Auto", self.on_github("README.md"))

    def test_robot_gone_and_offline_upload_kept(self):
        self.computer("a")
        self.robot["2026-12-24_15-00-00_Auto_RED.wpilog"] = (log_bytes(), 60)
        rl.pull("adb")
        self.connected = False
        self.assertEqual(rl.pull("adb"), 0)
        moved = self.remote.with_name("gone.git")
        self.remote.rename(moved)
        with self.assertRaises(RuntimeError):
            rl.upload()
        self.assertTrue(rl.pending())
        moved.rename(self.remote)
        rl.upload()
        self.assertIn("Auto_RED", self.on_github("README.md"))

    def test_log_cut_off_by_power_loss(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Teleop_RED.wpilog"
        self.robot[name] = (log_bytes()[:-10], 60)
        rl.pull("adb")
        info = rl.read_json(rl.INFO / (name[:-7] + ".json"), {})
        self.assertEqual((info["opmode"], info["battery_lowest"], info["ran_seconds"]), ("Teleop", 11.8, 1))


if __name__ == "__main__":
    unittest.main()
