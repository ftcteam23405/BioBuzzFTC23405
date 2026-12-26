"""Temporary check: can this computer control Blackmagic Camera on an iPhone and copy the clip over?

python iphone_test.py <iPhone's address>

Records one 3 second clip on the phone. Doesn't change any settings or delete anything.
"""
import json
import re
import ssl
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

API = "/control/api/v1"
# the phone makes its own certificate, so there's nothing to check it against
TLS = ssl.create_default_context()
TLS.check_hostname, TLS.verify_mode = False, ssl.CERT_NONE
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=TLS))


def ask(url, method="GET", some=None):
    """Returns (status, type, body). Status 0 means it couldn't be reached."""
    request = urllib.request.Request(url, method=method, headers={"Range": f"bytes=0-{some - 1}"} if some else {})
    try:
        with opener.open(request, timeout=6) as r:
            return r.status, r.headers.get("Content-Type", ""), r.read(some or 3_000_000)
    except urllib.error.HTTPError as e:
        with e:
            return e.code, e.headers.get("Content-Type", ""), e.read(500)
    except OSError as e:
        return 0, "", str(e).encode()


def show(base, path, method="GET", limit=700):
    status, _, body = ask(base + API + path, method)
    print(f"{method} {path}: {status} {body.decode(errors='replace')[:limit]}")
    try:
        return json.loads(body) if status == 200 else None
    except ValueError:
        return None


def find_phone(host):
    for base in (f"https://{host}:4444", f"http://{host}:4444", f"https://{host}", f"http://{host}"):
        status, _, body = ask(base + API + "/transports/0/record")
        print(f"{base}: {status or 'no answer'} {body.decode(errors='replace')[:120]}")
        if status in (200, 401, 403):
            return base
    sys.exit("Couldn't reach the app. Keep it open on the camera screen, on the same WiFi, with HTTP Server on.")


def list_commands(base):
    """The app serves its own manual. Look in it for anything about clips or files."""
    status, _, page = ask(base + "/control/documentation.html")
    print("manual:", status)
    files = set(re.findall(r"[\w./-]+\.ya?ml", page.decode(errors="replace")))
    for file in sorted(files):
        status, _, text = ask(urllib.parse.urljoin(base + "/control/documentation.html", file))
        print(f"  {file}: {status}", re.findall(r"^\s{2}(/[^\s:]+):", text.decode(errors="replace"), re.M))


def find_clips(value):
    """Every file path mentioned anywhere in the answer."""
    if isinstance(value, dict):
        for k, v in value.items():
            if k in ("filePath", "path", "fileName") and isinstance(v, str):
                yield v
            yield from find_clips(v)
    elif isinstance(value, list):
        for v in value:
            yield from find_clips(v)


def main():
    if len(sys.argv) != 2:
        sys.exit("python iphone_test.py <iPhone's address>")
    base = find_phone(sys.argv[1])
    list_commands(base)
    print("\n--- what it can film")
    show(base, "/system/product")
    show(base, "/system/format")
    show(base, "/system/supportedFormats", limit=6000)
    show(base, "/media/workingset")

    print("\n--- record for 3 seconds")
    before = set(find_clips(show(base, "/clips", limit=300)))
    try:
        show(base, "/transports/0/record", "POST")
        time.sleep(3)
        on = show(base, "/transports/0/record")
    finally:
        show(base, "/transports/0/stop", "POST")
    time.sleep(3)
    off = show(base, "/transports/0/record")
    print("RECORDING STARTED:", bool(on and on.get("recording")))
    print("RECORDING STOPPED:", bool(off and off.get("recording") is False))

    print("\n--- copy the clip")
    clips = [c for c in find_clips(show(base, "/clips", limit=1500)) if c not in before]
    print("new clips:", clips)
    status, kind, page = ask(base + "/")
    print("front page:", status, kind, re.findall(r'(?:href|src)="([^"]+)"', page.decode(errors="replace"))[:20])
    for clip in clips:
        name = urllib.parse.quote(clip.lstrip("/"))
        for place in ("/", "/mnt/", "/media/", "/clips/", API + "/clips/", API + "/media/"):
            status, kind, start = ask(base + place + name, some=1024)
            print(f"  {place}{name}: {status} {kind}", "<- THIS IS THE VIDEO" if start[4:8] == b"ftyp" else "")


if __name__ == "__main__":
    main()
