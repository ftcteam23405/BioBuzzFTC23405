"""Copies new videos off an iPhone by itself, over WiFi or a USB cable. Nothing has to be tapped or installed on the phone.

It uses the same connection as Apple's own computer apps. That needs a cable once, to trust the computer and to turn on
"Show this iPhone when on Wi-Fi". After that the phone only has to be on the same WiFi.
"""
import asyncio
import contextlib
import json
import time
import traceback
from pathlib import Path

FOLDER = "/DCIM"
VIDEOS = (".mov", ".mp4", ".m4v")
CHUNK = 1 << 20


class IPhoneError(Exception):
    """Something the person can fix. The message is shown on the page."""


async def cabled():
    """The ids of the iPhones plugged in with a cable."""
    from pymobiledevice3.exceptions import PyMobileDevice3Exception
    from pymobiledevice3.usbmux import list_devices
    try:
        return [d.serial for d in await list_devices() if d.connection_type == "USB"]
    except (PyMobileDevice3Exception, OSError):
        return []  # Apple's app isn't open. It's only needed for the cable


async def pair():
    """Trusts the iPhone that's plugged in, and lets this computer reach it over WiFi. Returns its id."""
    from pymobiledevice3.exceptions import PyMobileDevice3Exception
    from pymobiledevice3.lockdown import create_using_usbmux
    phones = await cabled()
    if len(phones) != 1:
        raise IPhoneError("Unplug the other iPhone or iPad first." if phones else
                          "Plug the iPhone in with a USB cable and unlock it. On Windows, Apple's Apple Devices app also "
                          "has to be open. Then press Connect iPhone again.")
    try:
        async with await create_using_usbmux(serial=phones[0], pair_timeout=60) as phone:
            await phone.set_enable_wifi_connections(True)
    except (PyMobileDevice3Exception, OSError, asyncio.TimeoutError) as e:
        raise IPhoneError("The iPhone didn't connect. Unlock it, tap Trust, type its passcode, and press Connect iPhone "
                          "again.") from e
    return phones[0]


@contextlib.asynccontextmanager
async def open_files(phone_id):
    """The photo folder of that one iPhone. Uses the cable if it's plugged in, because that's faster."""
    from pymobiledevice3.lockdown import create_using_mobdev2, create_using_usbmux
    from pymobiledevice3.services.afc import AfcService
    if phone_id in await cabled():
        opening = create_using_usbmux(serial=phone_id, autopair=False)
    else:
        opening = create_using_mobdev2(udid=phone_id)
    async with await asyncio.wait_for(opening, 30) as phone, AfcService(phone) as files:
        yield files


class IPhone:
    """Only its own thread talks to the phone. The page just changes on and pairing, and reads note."""

    def __init__(self, saved, begin, finish, pair=pair, open_files=open_files):
        """saved: file that remembers which phone it is. begin(name) makes a job for a new video, finish(job) is called
        when its file is complete."""
        self.saved, self.begin, self.finish = Path(saved), begin, finish
        self.pair, self.open_files = pair, open_files
        try:
            known = json.loads(self.saved.read_text("utf-8"))
        except (OSError, ValueError):
            known = {}
        self.id, self.on = known.get("id"), known.get("on", False)
        self.pairing = False
        self.note = ""
        self.since = time.time()  # older videos stay on the phone
        self.sizes = {}           # new video -> its size the last time, to tell when the phone is done writing it
        self.jobs = {}            # new video -> its job, from when copying starts
        self.done = set()         # videos that were copied, or were there before

    def remember(self):
        self.saved.parent.mkdir(parents=True, exist_ok=True)
        self.saved.write_text(json.dumps(dict(id=self.id, on=self.on)), "utf-8")

    def switch(self, on):
        """Videos filmed while it's off aren't copied later either."""
        if on and not self.on:
            self.since = time.time()
        self.on = on
        self.remember()

    def watch(self):
        """Runs for as long as Shot Lab does."""
        # Windows' normal loop can't look for phones on the WiFi
        loop = asyncio.SelectorEventLoop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(self.keep_copying())

    async def keep_copying(self, pause=2.0):
        while True:
            try:
                if self.pairing:
                    await self.connect()
                elif self.on and self.id:
                    self.note = self.note or "Looking for the iPhone…"
                    async with self.open_files(self.id) as files:
                        while self.on and not self.pairing:
                            self.note = "Connected. New videos copy over by themselves."
                            await self.copy_new(files)
                            await asyncio.sleep(pause)
                else:
                    self.note = ""
            except IPhoneError as e:
                self.note = str(e)
            except ImportError:
                self.note = "Run pip install -r requirements.txt, then restart Shot Lab."
            except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError):
                self.note = self.lost()
            except Exception as e:
                if not type(e).__module__.startswith("pymobiledevice3"):
                    traceback.print_exc()
                self.note = self.lost()
            await asyncio.sleep(pause)

    @staticmethod
    def lost():
        return "Can't reach the iPhone. Unlock it and check that it's on the same WiFi. It tries again by itself."

    async def connect(self):
        self.note = "Connecting. If the iPhone asks, tap Trust and type its passcode."
        try:
            self.id = await self.pair()
            self.switch(True)
        finally:
            self.pairing = False

    async def new_videos(self, files):
        """[(path, size)] of the videos filmed since Shot Lab opened, that the phone is done writing."""
        ready = []
        for folder in await files.listdir(FOLDER):
            folder = f"{FOLDER}/{folder}"
            info = await files.stat(folder)
            # a folder changes when a video is added. skipping the others saves looking through years of videos
            if info["st_ifmt"] != "S_IFDIR" or info["st_mtime"].timestamp() < self.since:
                continue
            for name in await files.listdir(folder):
                path = f"{folder}/{name}"
                if path in self.done or not name.lower().endswith(VIDEOS):
                    continue
                info = await files.stat(path)
                if info["st_birthtime"].timestamp() < self.since:
                    self.done.add(path)
                    continue
                size, before = info["st_size"], self.sizes.get(path)
                self.sizes[path] = size
                if size and size == before:
                    ready.append((path, size))
        return ready

    async def copy_new(self, files):
        ready = await asyncio.wait_for(self.new_videos(files), 120)
        for path in set(self.jobs) - {p for p, _ in ready}:
            self.jobs.pop(path).update(status="error", error="That video was deleted from the iPhone before it was copied.")
        for path, size in ready:
            if not self.on:
                return
            if path not in self.jobs:
                self.jobs[path] = self.begin(path.rsplit("/", 1)[-1])
            await self.copy(files, path, size, self.jobs[path])
            self.done.add(path)
            self.finish(self.jobs.pop(path))

    async def copy(self, files, path, size, job):
        """Goes on from where it stopped if the WiFi dropped."""
        target = Path(job["path"])
        part = target.with_suffix(".part")  # so half a video is never taken for a whole one
        with open(part, "ab") as out:
            video = await asyncio.wait_for(files.fopen(path), 30)
            await asyncio.wait_for(files.fseek(video, out.tell()), 30)
            while out.tell() < size:
                chunk = await asyncio.wait_for(files.fread(video, min(CHUNK, size - out.tell())), 60)
                if not chunk:
                    raise OSError("The video ended early.")
                out.write(chunk)
                job["progress"] = out.tell() / size
            await asyncio.wait_for(files.fclose(video), 30)
        part.replace(target)
