#!/usr/bin/python3
"""Save the emulated Mosaico screen to a PNG (or keep updating it with --loop).

Reads `part display render` from esp-emu's control channel (--control-tcp).
Usage: emulator/screen.py [out.png] [--port 5556] [--loop]
"""
import argparse, socket, struct, time
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument("out", nargs="?", default="screen.png")
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=5556)
ap.add_argument("--loop", action="store_true", help="keep refreshing the PNG every second")
args = ap.parse_args()

sock = socket.create_connection((args.host, args.port))
f = sock.makefile("rwb")
img = Image.new("RGB", (480, 480))

def poll():
    f.write(b"part display render\n"); f.flush()
    line = f.readline().decode().strip()
    if not line.startswith("ok"):
        raise SystemExit("emulator: " + line)
    data = line[2:].strip()
    if not data:
        return False
    raw = bytes.fromhex(data)
    first, count, w, h = struct.unpack_from("<HHHH", raw)
    rows = Image.frombytes("RGBA", (w, count), raw[8:8 + w * count * 4]).convert("RGB")
    img.paste(rows, (0, first))
    return True

poll()
img.save(args.out)
print("saved", args.out)
while args.loop:
    time.sleep(1)
    if poll():
        img.save(args.out)
