"""Runs the whole path with a fake robot and a real git + LFS repository in a temp folder.  python -m unittest"""
import hashlib
import json
import os
import shutil
import struct
import subprocess
import tempfile
import time
import unittest
from datetime import datetime, timezone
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
        self.bad = set()  # logs that won't copy
        self.refused = set()  # LFS ids GitHub won't take
        self.copied = []  # every copy tried, in order
        rl.retry_copy.clear()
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
            if "--object-id" in args and self.refused.intersection(args):
                # like the real thing: the rest of the group still goes up
                rest = [a for a in args if a not in self.refused]
                if rest[-1] != "origin":
                    self.real_run(*rest, **options)
                raise RuntimeError("simulated: too big")
            if "push" in args and "lfs" not in args and self.refused:
                staged = self.real_run("git", "-C", rl.REPO, "lfs", "ls-files", "--long")
                assert not any(i in staged for i in self.refused), "pushed a commit with a refused log in it"
            return self.real_run(*args, **options)
        if args[1] == "devices":
            return "List of devices attached\n" + ("hub\tdevice\nphone\tunauthorized" if self.connected else "")
        if args[3] == "pull":
            name = args[4].rsplit("/", 1)[1]
            self.copied.append(name)
            if name in self.bad or name not in self.robot:
                raise RuntimeError("simulated: adb took too long")
            Path(args[5]).write_bytes(self.robot[name][0])
            return ""
        if "[ -e" in args[4]:
            return "yes" if any(f"/{name} " in args[4] for name in self.robot) else "no"
        if "echo yes" in args[4]:
            return "yes"
        now = 1_000_000
        return "\r\n".join([f"{now} -0600"] + [f"{len(data)} {now - age} {n}" for n, (data, age) in self.robot.items()])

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
        self.assertIn(f"| [15:42:07](logs/{name}) | Teleop | RED | 12 | 2:05 | 13.1 V, 11.8 V | lt abc1234 |  |  |", index)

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

    def edit(self, name, **changes):
        path = rl.INFO / (name + ".json")
        rl.write_json(path, {**rl.read_json(path, {}), **changes})

    def test_started_is_when_start_was_pressed(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Auto_RED"
        never = "2026-12-24_16-00-00_Auto_RED"
        self.robot = {name + ".wpilog": (log_bytes(), 60),
                      never + ".wpilog": (log_bytes().replace(record(4, 5_000_000, b"\1"), b""), 60)}
        rl.pull("adb")
        # the robot is at -0600, and Start was pressed 5 s into the log
        expected = datetime(2026, 12, 24, 21, 0, 5, tzinfo=timezone.utc).timestamp() * 1000
        self.assertEqual(rl.read_json(rl.INFO / (name + ".json"), {})["started"], expected)
        self.assertIsNone(rl.read_json(rl.INFO / (never + ".json"), {})["started"])

    def test_started_uses_the_logs_own_time_zone_if_it_has_one(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Auto_RED"
        zone = (record(0, 0, b"\0" + struct.pack("<II", 7, 12) + b"Info/Started" + struct.pack("<I", 6) + b"string"
                       + struct.pack("<I", 0)) + record(7, 0, b"2026-12-24T15:00:00-0800"))
        self.robot[name + ".wpilog"] = (log_bytes() + zone, 60)
        rl.pull("adb")
        expected = datetime(2026, 12, 24, 23, 0, 5, tzinfo=timezone.utc).timestamp() * 1000
        self.assertEqual(rl.read_json(rl.INFO / (name + ".json"), {})["started"], expected)

    def test_older_logs_get_started_once_and_keep_what_was_added(self):
        self.computer("a")
        here, elsewhere = "2026-12-24_15-00-00_Auto_RED", "2026-12-24_16-00-00_Auto_RED"
        self.robot = {name + ".wpilog": (log_bytes(), 60) for name in (here, elsewhere)}
        rl.pull("adb")
        for name in (here, elsewhere):
            path = rl.INFO / (name + ".json")
            info = {**rl.read_json(path, {}), "note": "good run", "shot_lab": ["a.mp4"]}
            del info["started"]
            rl.write_json(path, info)
        (rl.LOGS / (elsewhere + ".wpilog")).write_text("version https://git-lfs.github.com/spec/v1")
        rl.pull("adb")
        info = rl.read_json(rl.INFO / (here + ".json"), {})
        self.assertIsNotNone(info["started"])
        self.assertEqual((info["note"], info["shot_lab"]), ("good run", ["a.mp4"]))
        self.assertNotIn("started", rl.read_json(rl.INFO / (elsewhere + ".json"), {}))

    def test_shot_lab_video_uploads_and_can_be_removed(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Auto_RED"
        self.robot[name + ".wpilog"] = (log_bytes(), 60)
        rl.pull("adb")
        rl.upload()
        self.edit(name, shot_lab=["a.mp4", "b.mp4"])
        self.assertTrue(rl.pending())
        rl.upload()
        self.assertIn("| a.mp4, b.mp4 |  |", self.on_github("README.md"))
        self.edit(name, shot_lab=[])
        rl.upload()
        self.assertNotIn("a.mp4", self.on_github("README.md"))

    def test_note_and_videos_from_different_computers(self):
        name = "2026-12-24_15-00-00_Auto_RED"
        self.robot[name + ".wpilog"] = (log_bytes(), 60)
        self.computer("a")
        rl.pull("adb")
        rl.upload()
        self.computer("b")
        self.edit(name, note="new turret P")
        self.computer("a")
        self.edit(name, shot_lab=["a.mp4"])
        rl.upload()
        self.computer("b")
        rl.upload()
        info = json.loads(self.on_github(f"info/{name}.json"))
        self.assertEqual((info["note"], info["shot_lab"]), ("new turret P", ["a.mp4"]))

        self.edit(name, shot_lab=["a.mp4", "b.mp4"])
        self.computer("a")
        self.edit(name, shot_lab=["a.mp4", "c.mp4"])
        rl.upload()
        self.computer("b")
        rl.upload()
        self.assertEqual(set(json.loads(self.on_github(f"info/{name}.json"))["shot_lab"]), {"a.mp4", "b.mp4", "c.mp4"})

    def test_copying_a_log_again_does_not_drop_its_video(self):
        name = "2026-12-24_15-00-00_Auto_RED"
        self.robot[name + ".wpilog"] = (log_bytes(), 60)
        self.computer("a")
        self.computer("b")
        self.computer("a")
        rl.pull("adb")
        self.edit(name, shot_lab=["a.mp4"])
        rl.upload()
        self.computer("b")  # copies the same log before it hears about the video
        rl.pull("adb")
        rl.upload()
        self.assertEqual(json.loads(self.on_github(f"info/{name}.json"))["shot_lab"], ["a.mp4"])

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

    def test_one_log_that_wont_copy(self):
        self.computer("a")
        old, bad, new = ("2026-12-24_15-00-00_Old_RED.wpilog", "2026-12-24_16-00-00_Bad_RED.wpilog",
                         "2026-12-24_17-00-00_New_RED.wpilog")
        self.robot = {name: (log_bytes(), 60) for name in (old, bad)}
        self.bad = {bad}
        self.assertEqual(rl.pull("adb"), 1)
        self.robot[new] = (log_bytes(), 60)
        self.assertEqual(rl.pull("adb"), 1)
        self.assertEqual(self.copied, [bad, old, new])  # not tried again right away

        rl.retry_copy[bad] = 0
        self.bad = set()
        self.assertEqual(rl.pull("adb"), 1)
        self.assertEqual({p.name for p in rl.LOGS.iterdir()}, {old, bad, new})

    def test_robot_deletes_a_log_during_the_copy(self):
        self.computer("a")
        gone, kept = "2026-12-24_16-00-00_Gone_RED.wpilog", "2026-12-24_15-00-00_Kept_RED.wpilog"
        self.robot = {name: (log_bytes(), 60) for name in (gone, kept)}
        fake = rl.run

        def run(*args, **options):
            if args[0] == "adb" and args[3:4] == ("pull",):
                self.robot.pop(gone, None)
            return fake(*args, **options)
        rl.run = run
        self.assertEqual(rl.pull("adb"), 1)
        self.assertEqual(rl.retry_copy, {})

    def test_unplugged_during_a_copy_blames_no_log(self):
        self.computer("a")
        names = ["2026-12-24_16-00-00_A_RED.wpilog", "2026-12-24_15-00-00_B_RED.wpilog"]
        self.robot = {name: (log_bytes(), 60) for name in names}
        self.bad = set(names)
        fake = rl.run

        def run(*args, **options):
            if args[0] == "adb" and args[3:4] == ("pull",):
                self.connected = False
            return fake(*args, **options)
        rl.run = run
        self.assertEqual(rl.pull("adb"), 0)
        self.assertEqual((len(self.copied), rl.retry_copy), (1, {}))

    def test_one_log_github_wont_take(self):
        self.computer("a")
        big, small, later = ("2026-12-24_15-00-00_Big_RED.wpilog", "2026-12-24_16-00-00_Small_RED.wpilog",
                             "2026-12-24_17-00-00_Later_RED.wpilog")
        data = {big: log_bytes((12.0, 11.0)), small: log_bytes(), later: log_bytes((12.5, 12.0))}
        self.refused = {hashlib.sha256(data[big]).hexdigest()}
        self.robot = {name: (data[name], 60) for name in (big, small)}
        rl.pull("adb")
        # an older version of this tool left a commit with the bad log in it
        rl.commit("Add robot logs")
        self.assertEqual(set(rl.upload()), {big[:-7]})
        self.robot[later] = (data[later], 60)
        rl.pull("adb")
        self.assertEqual(set(rl.upload()), {big[:-7]})
        index = self.on_github("README.md")
        self.assertIn(small, index)
        self.assertIn(later, index)
        self.assertNotIn(big, index)
        self.assertTrue((rl.LOGS / big).exists())
        self.assertTrue(rl.pending())

        self.refused = set()
        self.assertEqual(rl.upload(), {})
        self.assertIn(big, self.on_github("README.md"))
        self.assertFalse(rl.pending())

    def test_damaged_log_is_still_listed(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Teleop_RED.wpilog"
        self.robot[name] = (log_bytes() + record(0, 0, b"\0\1"), 60)
        self.assertEqual(rl.pull("adb"), 1)
        self.assertEqual(rl.read_json(rl.INFO / (name[:-7] + ".json"), {})["opmode"], "Teleop")

    def test_log_cut_off_by_power_loss(self):
        self.computer("a")
        name = "2026-12-24_15-00-00_Teleop_RED.wpilog"
        self.robot[name] = (log_bytes()[:-10], 60)
        rl.pull("adb")
        info = rl.read_json(rl.INFO / (name[:-7] + ".json"), {})
        self.assertEqual((info["opmode"], info["battery_lowest"], info["ran_seconds"]), ("Teleop", 11.8, 1))


if __name__ == "__main__":
    unittest.main()
