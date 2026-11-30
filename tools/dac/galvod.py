"""Run a galvo plan with exact timing and log every move (Pi 4B, GP8403 in the 0-10 V range).

Plan on stdin, one step per line:  dac_x dac_y dwell_ms [tag]
Each step ramps both channels to the target at <= 0.1 V per DAC update (about 0.45 V/ms at the
measured ~4500 two-channel updates/s; the other galvo scripts allow 1 V/ms), then holds for
dwell_ms. Log on stdout, one line per step:
    i t_start_us t_reached_us dac_x dac_y tag
in CLOCK_MONOTONIC microseconds, the same clock spotd uses on this Pi, so camera B's frames
can be matched to moves exactly. Ramps from the position in galvo_state (shared with move.py,
on disk), writes nothing before the first move, saves the position after every step and on
SIGHUP/SIGTERM, and parks at 5 V / 5 V (galvo 0 V) at the end.

usage: python3 galvod.py [--lead-ms 500] < plan.txt
"""
import argparse
import math
import signal
import sys
import time

import galvo_state
import gp8403

STEP_V = 0.1


def _exit(signum, frame):
    raise SystemExit(128 + signum)


def us():
    return time.monotonic_ns() // 1000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lead-ms", type=float, default=500, help="wait before the first move")
    ap.add_argument("--no-park", action="store_true")
    a = ap.parse_args()
    plan = []
    for line in sys.stdin:
        p = line.split()
        if p:
            plan.append((float(p[0]), float(p[1]), float(p[2]), p[3] if len(p) > 3 else "-"))
    for vx, vy, _, _ in plan:
        assert 0.0 <= vx <= 10.0 and 0.0 <= vy <= 10.0, (vx, vy)
    signal.signal(signal.SIGHUP, _exit)
    signal.signal(signal.SIGTERM, _exit)
    x, y = galvo_state.read()
    d = gp8403.GP8403(range_volts=10)

    def go(gx, gy):
        nonlocal x, y
        n = max(1, math.ceil(max(abs(gx - x), abs(gy - y)) / STEP_V))
        x0, y0 = x, y
        for i in range(1, n + 1):
            x, y = x0 + (gx - x0) * i / n, y0 + (gy - y0) * i / n
            d.set_xy(x, y)
        x, y = gx, gy
        d.refresh_range()
        galvo_state.write(x, y)

    out = sys.stdout
    try:
        time.sleep(a.lead_ms / 1e3)
        for i, (vx, vy, dwell, tag) in enumerate(plan):
            t0 = us()
            go(vx, vy)
            t1 = us()
            out.write(f"{i} {t0} {t1} {vx:.4f} {vy:.4f} {tag}\n")
            end = t1 + dwell * 1e3
            while us() < end:
                d.refresh_range()
                time.sleep(min(0.05, max(0.0, (end - us()) / 1e6)))
        if not a.no_park:
            go(5.0, 5.0)
            out.write(f"{len(plan)} {us()} {us()} 5.0000 5.0000 park\n")
    finally:
        galvo_state.write(x, y)
        d.close()
        out.flush()


if __name__ == "__main__":
    main()
