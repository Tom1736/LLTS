#!/usr/bin/env python3
"""Move the galvo to fixed DAC voltages (0-10 V range) and leave it there.

DAC 5 V / 5 V is the galvo centre (0 V at the galvo, through the analog stage, see
docs/galvo-analog-stage.md). Channel 0 = X, channel 1 = Y.

No ramp (since 2026-12-02): each move is one DAC update (two I2C messages, ~0.2 ms on the
Pi 4B) straight to the target; the galvo drivers handle the jump. Before that, moves were ramped
at 0.1 V per update (~0.45 V/ms), which made the tracker visibly slow to catch a fast object.
The script still keeps track of where the DAC is (the GP8403 can't be read back), for --where
and for callers that need the direction of the last move (hysteresis). The last position is kept in POS_FILE together with the boot
id; after a reboot the DAC is at its power-up value, 0 V / 0 V, and the file is ignored.
The other galvo scripts end at 0 V without updating POS_FILE: after running one of them, pass
--from 0 0 once.

usage: galvo_move.py X Y            move to DAC X, Y volts (0..10), then exit (outputs stay)
       galvo_move.py --serve        read "X Y" lines on stdin, answer "ok X Y" once each move
                                    has settled; "q" or end of input quits
       galvo_move.py --where        print the position from POS_FILE
       [--from X Y]                 the DAC is really at X, Y (overrides POS_FILE)
       [--settle MS]                wait after each move before answering (default 20)
"""
import argparse
import os
import signal
import sys
import time

import gp8403

POS_FILE = os.path.expanduser("~/.llts_galvo_pos")
POWER_UP = (0.0, 0.0)          # GP8403 output after power-up
LIMIT_V = 10.0                 # 0-10 V range; gp8403 caps it again


def _boot_id():
    try:
        with open("/proc/sys/kernel/random/boot_id") as f:
            return f.read().strip()
    except OSError:
        return "unknown"


def read_pos():
    try:
        with open(POS_FILE) as f:
            boot, x, y = f.read().split()
        if boot == _boot_id():
            return float(x), float(y)
    except (OSError, ValueError):
        pass
    return POWER_UP


def write_pos(x, y):
    tmp = POS_FILE + ".tmp"
    with open(tmp, "w") as f:
        f.write(f"{_boot_id()} {x:.4f} {y:.4f}\n")
    os.replace(tmp, POS_FILE)


def check(v):
    if not 0.0 <= v <= LIMIT_V:
        raise ValueError(f"{v} V is outside 0..{LIMIT_V} V")
    return v


class Galvo:
    def __init__(self, start=None):
        self.dac = gp8403.GP8403(range_volts=10)
        self.x, self.y = start if start is not None else read_pos()

    def move(self, x, y):
        """Jump from the current position to (x, y) in one DAC update. The position is saved."""
        x, y = check(x), check(y)
        try:
            self.dac.set_xy(x, y)
            self.x, self.y = x, y
            self.dac.refresh_range()
        finally:
            self.save()

    def save(self):
        write_pos(self.x, self.y)

    def close(self):
        self.dac.close()


def _exit(signum, frame):
    raise SystemExit(128 + signum)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("xy", nargs="*", type=float)
    p.add_argument("--serve", action="store_true")
    p.add_argument("--where", action="store_true")
    p.add_argument("--from", dest="start", nargs=2, type=float, metavar=("X", "Y"))
    p.add_argument("--settle", type=float, default=20, help="ms to wait after each move")
    a = p.parse_args()
    if a.where:
        print("%.3f %.3f" % read_pos())
        return
    if not a.serve and len(a.xy) != 2:
        p.error("give X Y, or --serve")
    if a.start:
        for v in a.start:
            check(v)
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGPIPE):
        signal.signal(s, _exit)

    g = Galvo(tuple(a.start) if a.start else None)
    try:
        if not a.serve:
            g.move(*a.xy)
            time.sleep(a.settle / 1000)
            print(f"galvo DAC {g.x:.3f} {g.y:.3f}")
            return
        print(f"ready {g.x:.3f} {g.y:.3f}", flush=True)
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            if line == "q":
                break
            try:
                x, y = map(float, line.split())
                g.move(x, y)
            except ValueError as e:
                print(f"err {e}", flush=True)
                continue
            time.sleep(a.settle / 1000)
            print(f"ok {g.x:.3f} {g.y:.3f}", flush=True)
    finally:
        g.close()


if __name__ == "__main__":
    main()
