"""Everything in Shot Lab's data folder as one zip file, to move it to another computer."""
import os
import re
import shutil
import time
import zipfile

# play.mp4 is left out, because it's only a copy of the video that gets made again when it's needed
VIDEO_FILE = re.compile(r"(\d+)/(video\.mp4|start\.jpg|(measured|left_out|log|overlay)\.json|shots\.csv)")
OTHER_FILE = re.compile(r"logs/[\w.-]+\.json|scales/[\w .-]+\.(json|jpg)|(linked_logs|hive)\.json")


def save_all(data, out, busy=()):
    """Writes the zip to out, which can be a download that's still going. busy: ids of videos that aren't complete."""
    with zipfile.ZipFile(out, "w", zipfile.ZIP_STORED) as z:  # videos don't get any smaller
        for file in sorted(data.rglob("*")):
            name = file.relative_to(data).as_posix()
            video = VIDEO_FILE.fullmatch(name)
            if video and video[1] not in busy or OTHER_FILE.fullmatch(name):
                info = zipfile.ZipInfo.from_file(file, name)
                with open(file, "rb") as f, z.open(info, "w", force_zip64=True) as to:
                    shutil.copyfileobj(f, to, 1 << 20)


def load_all(data, file):
    """Adds the videos from a saved file. Anything that's already here stays as it is. Returns the ids of new videos."""
    with zipfile.ZipFile(file) as z:
        files = [i for i in z.infolist() if VIDEO_FILE.fullmatch(i.filename) or OTHER_FILE.fullmatch(i.filename)]
        files.sort(key=lambda i: i.filename.endswith("/video.mp4"))  # last, so a video that has one is complete
        new = {m[1] for i in files if (m := VIDEO_FILE.fullmatch(i.filename)) and not (data / m[1] / "video.mp4").exists()}
        for info in files:
            video, to = VIDEO_FILE.fullmatch(info.filename), data / info.filename
            if video and video[1] not in new or to.exists():
                continue
            to.parent.mkdir(parents=True, exist_ok=True)
            part = to.with_name(to.name + ".part")
            with z.open(info) as f, open(part, "wb") as out:
                shutil.copyfileobj(f, out, 1 << 20)
            made = time.mktime((*info.date_time, 0, 0, -1))
            os.utime(part, (made, made))  # the robot's newest run is found by this
            part.replace(to)
    return new
