#!/usr/bin/python3
"""Turn the two emulated knobs continuously so CH1 shows a sine and CH2 a triangle.

Talks to esp-emu's control channel (--control-tcp 127.0.0.1:5556).
Usage: emulator/wiggle.py [--hz 2]
"""
import argparse, math, socket, time

ap = argparse.ArgumentParser()
ap.add_argument("--hz", type=float, default=2.0)
ap.add_argument("--port", type=int, default=5556)
a = ap.parse_args()
try:
    f = socket.create_connection(("127.0.0.1", a.port)).makefile("rwb")
except OSError as e:
    raise SystemExit("cannot reach esp-emu control port %d (%s): start ./run.sh first" % (a.port, e))
print("wiggling knob1 (CH1, sine) and knob2 (CH2, triangle) at %.1f Hz, Ctrl-C to stop" % a.hz)
print("note: screen.py cannot connect while this runs (one control client at a time)")
t0 = time.time(); last = 0
while True:
    ph = (time.time() - t0) * a.hz
    p1 = 50 + 40 * math.sin(2 * math.pi * ph)
    p2 = 10 + 80 * abs(2 * (ph % 1) - 1)
    for name, p in (("knob1", p1), ("knob2", p2)):
        f.write(b"part %s input set:position=%d\n" % (name.encode(), p)); f.flush()
        r = f.readline().decode().strip()
        if not r.startswith("ok"):
            raise SystemExit("esp-emu: %s %s" % (name, r or "connection closed"))
    if time.time() - last > 1:
        last = time.time(); print("\rknob1 %3d%%  knob2 %3d%%" % (p1, p2), end="", flush=True)
    time.sleep(0.005)
