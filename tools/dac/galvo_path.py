#!/usr/bin/env python3
"""Move the galvo along a known path and log every DAC write: a moving laser spot as a test target
with ground truth (aimcam_crop -L follows the spot).

The DAC is written every --dt ms (one I2C update each, at most STEP_V per update like galvo_move),
starting and ending with galvo_move's ramp at the centre. Log: t_us (CLOCK_MONOTONIC after the
write, the clock of the V4L2 timestamps), x, y (DAC volts).
Shapes, around --center, amplitude --amp V:
  vsine  DAC X (moves the spot vertically in the images), sine at --freq Hz
  hsine  DAC Y (horizontally)
  circle both, 90 deg apart
  steps  DAC X jumps between centre - amp and centre + amp every 1 / (2 freq) s (ramped by STEP_V)
Laser safety: the beam moves within --amp of the centre; keep faces out of that area.

usage: galvo_path.py SHAPE [--amp V] [--freq HZ] [--dur S] [--center X,Y] [--dt MS] [--log file.csv]
"""
import argparse
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from galvo_move import STEP_V, Galvo  # noqa: E402


def _exit(signum, frame):
    raise SystemExit(128 + signum)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("shape", choices=["vsine", "hsine", "circle", "steps"])
    ap.add_argument("--amp", type=float, default=1.0)
    ap.add_argument("--freq", type=float, default=1.0)
    ap.add_argument("--dur", type=float, default=5.0)
    ap.add_argument("--center", default="5,5")
    ap.add_argument("--dt", type=float, default=0.5, help="ms between DAC writes")
    ap.add_argument("--log", default="galvo_path.csv")
    a = ap.parse_args()
    cx, cy = (float(v) for v in a.center.split(","))
    if not (0.5 <= cx - a.amp and cx + a.amp <= 9.5 and 0.5 <= cy - a.amp and cy + a.amp <= 9.5):
        ap.error("path leaves 0.5..9.5 V")
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)

    def target(t):
        w = 2 * math.pi * a.freq * t
        if a.shape == "vsine":
            return cx + a.amp * math.sin(w), cy
        if a.shape == "hsine":
            return cx, cy + a.amp * math.sin(w)
        if a.shape == "circle":
            return cx + a.amp * math.sin(w), cy + a.amp * math.cos(w)
        return cx + (a.amp if int(2 * a.freq * t) % 2 else -a.amp), cy

    g = Galvo()
    log = []
    try:
        g.move(*target(0.0))                       # ramped to the start
        time.sleep(0.05)
        t0 = time.monotonic()
        nxt = t0
        while True:
            now = time.monotonic()
            t = now - t0
            if t > a.dur:
                break
            tx, ty = target(t)
            dx, dy = tx - g.x, ty - g.y
            k = max(abs(dx), abs(dy)) / STEP_V
            if k > 1:                              # the DAC never jumps more than STEP_V
                dx, dy = dx / k, dy / k
            g.dac.set_xy(g.x + dx, g.y + dy)
            g.x, g.y = g.x + dx, g.y + dy
            log.append((time.monotonic_ns() // 1000, g.x, g.y))
            nxt += a.dt / 1000
            while time.monotonic() < nxt:
                pass
    finally:
        g.move(cx, cy)                             # ramped back, position saved
        g.close()
        with open(a.log, "w") as f:
            f.write("t_us,x,y\n")
            f.writelines(f"{t},{x:.4f},{y:.4f}\n" for t, x, y in log)
    print(f"{a.shape}: {len(log)} DAC writes in {a.dur} s, amp {a.amp} V at {a.freq} Hz; log {a.log}", file=sys.stderr)


if __name__ == "__main__":
    main()
