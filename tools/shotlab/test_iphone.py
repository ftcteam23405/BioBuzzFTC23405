"""Copying from an iPhone, against a fake one. Run: python -m unittest (from this folder)"""
import asyncio
import contextlib
import tempfile
import time
import unittest
from datetime import datetime
from pathlib import Path

from iphone import CHUNK, IPhone, IPhoneError

CLIP = bytes(range(256)) * (3 * CHUNK // 256) + b"end"


class FakeIPhone:
    """Its photo folder, laid out like a real one."""

    def __init__(self):
        now = time.time()
        self.changed = {"100APPLE": now - 9999, "101APPLE": now + 60}
        self.files = {"100APPLE/IMG_0001.MOV": (b"old", now - 9999), "101APPLE/IMG_0002.MOV": (b"older", now - 60),
                      "101APPLE/IMG_0003.HEIC": (b"photo", now + 60)}
        self.reads, self.drop_after, self.looked_at, self.at = 0, None, [], 0

    def film(self, name, data=CLIP):
        self.files[name] = (data, time.time() + 1)

    async def listdir(self, folder):
        if folder == "/DCIM":
            return list(self.changed)
        return [f.split("/")[1] for f in self.files if f.startswith(folder[len("/DCIM/"):] + "/")]

    async def stat(self, path):
        name = path[len("/DCIM/"):]
        self.looked_at.append(name)
        if name in self.changed:
            return dict(st_ifmt="S_IFDIR", st_mtime=datetime.fromtimestamp(self.changed[name]))
        data, born = self.files[name]
        return dict(st_ifmt="S_IFREG", st_size=len(data), st_birthtime=datetime.fromtimestamp(born))

    async def fopen(self, path):
        self.at = 0
        return path[len("/DCIM/"):]

    async def fseek(self, name, offset):
        self.at = offset

    async def fread(self, name, size):
        if self.drop_after is not None and self.reads >= self.drop_after:
            self.drop_after = None
            raise ConnectionResetError
        self.reads += 1
        chunk = self.files[name][0][self.at:self.at + size]
        self.at += len(chunk)
        return chunk

    async def fclose(self, name):
        pass


class IPhoneTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.phone, self.begun, self.finished, self.pair_error = FakeIPhone(), [], [], None
        self.watcher = self.open_shot_lab()

    def open_shot_lab(self):
        def begin(name):
            self.begun.append(name)
            return dict(name=name, path=str(self.folder / f"{len(self.begun)}.mp4"), progress=0)

        async def pair():
            if self.pair_error:
                raise IPhoneError(self.pair_error)
            return "my-iphone"

        @contextlib.asynccontextmanager
        async def open_files(phone_id):
            self.assertEqual(phone_id, "my-iphone")
            yield self.phone

        return IPhone(self.folder / "iphone.json", begin, self.finished.append, pair, open_files)

    def run_for(self, seconds=0.3):
        async def go():
            with contextlib.suppress(asyncio.TimeoutError):
                await asyncio.wait_for(self.watcher.keep_copying(pause=0.01), seconds)
        asyncio.run(go())

    def connect(self):
        self.watcher.pairing = True
        self.run_for()

    def test_new_video_copies_once_and_whole(self):
        self.connect()
        self.assertEqual(self.begun, [])  # nothing from before
        self.phone.film("101APPLE/IMG_0004.MOV")
        self.run_for()
        self.run_for()
        self.assertEqual([j["name"] for j in self.finished], ["IMG_0004.MOV"])
        self.assertEqual(Path(self.finished[0]["path"]).read_bytes(), CLIP)
        self.assertFalse(list(self.folder.glob("*.part")))

    def test_goes_on_after_the_wifi_drops(self):
        self.connect()
        self.phone.film("101APPLE/IMG_0004.MOV")
        self.phone.drop_after = 2
        self.run_for()
        self.assertEqual(self.begun, ["IMG_0004.MOV"])
        self.assertEqual(Path(self.finished[0]["path"]).read_bytes(), CLIP)
        self.assertEqual(self.phone.reads, 4)  # didn't start over

    def test_deleted_on_the_phone_while_the_wifi_is_gone(self):
        self.connect()
        self.phone.film("101APPLE/IMG_0004.MOV")
        jobs = self.watcher.jobs

        async def go():
            await self.watcher.copy_new(self.phone)
            self.phone.drop_after = 1
            with self.assertRaises(OSError):
                await self.watcher.copy_new(self.phone)
            job = jobs["/DCIM/101APPLE/IMG_0004.MOV"]
            del self.phone.files["101APPLE/IMG_0004.MOV"]
            await self.watcher.copy_new(self.phone)
            return job
        self.assertEqual(asyncio.run(go())["status"], "error")
        self.assertEqual((jobs, self.finished), ({}, []))

    def test_waits_until_the_phone_is_done_writing(self):
        self.connect()

        async def growing():
            self.phone.film("101APPLE/IMG_0004.MOV", b"")
            for n in range(1, 4):
                await self.watcher.copy_new(self.phone)
                self.phone.film("101APPLE/IMG_0004.MOV", CLIP[:n * 1000])
            self.assertEqual(self.begun, [])
            await self.watcher.copy_new(self.phone)
            await self.watcher.copy_new(self.phone)
        asyncio.run(growing())
        self.assertEqual(Path(self.finished[0]["path"]).read_bytes(), CLIP[:3000])

    def test_old_folders_are_not_looked_through(self):
        self.connect()
        self.assertNotIn("100APPLE/IMG_0001.MOV", self.phone.looked_at)

    def test_nothing_is_copied_while_it_is_off(self):
        self.connect()
        self.watcher.switch(False)
        self.phone.film("101APPLE/IMG_0004.MOV")
        self.run_for()
        self.phone.files["101APPLE/IMG_0004.MOV"] = (CLIP, time.time())
        time.sleep(0.05)
        self.watcher.switch(True)
        self.run_for()
        self.assertEqual(self.begun, [])

    def test_remembers_the_phone(self):
        self.connect()
        self.watcher = self.open_shot_lab()
        self.assertTrue(self.watcher.on)
        self.phone.film("101APPLE/IMG_0004.MOV")
        self.run_for()
        self.assertEqual(self.begun, ["IMG_0004.MOV"])

    def test_says_what_to_do_when_it_cannot_connect(self):
        self.pair_error = "Plug the iPhone in"
        self.watcher.pairing = True

        async def once():
            task = asyncio.ensure_future(self.watcher.keep_copying(pause=5))
            await asyncio.sleep(0.05)
            task.cancel()
        asyncio.run(once())
        self.assertEqual(self.watcher.note, "Plug the iPhone in")
        self.assertFalse(self.watcher.pairing)


if __name__ == "__main__":
    unittest.main()
