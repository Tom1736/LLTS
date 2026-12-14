#!/usr/bin/env python3
"""Optical timing check for the dual-rate layout (follow3d_dual.py). Runs on the Pi 4B.

The galvo moves the laser dot along a horizontal sine (--freq Hz, +-amp V around 5 V) while
  camera A (acam -T: 3 SLOW whole frames at 9.75 ms, then 7 FAST bands at 1 ms around the dot) and
  camera B (fastcam on the Pi 3B, its band fixed on the dot's row)
both find the dot. Each camera's dot column is fitted with a + b sin(wt) + c cos(wt) (+ 2nd
harmonic) over the frame times the fusion uses (dual_core: middle of exposure, camera B mapped
with --remote-offset-us 0); the phase difference is a time difference, whatever each camera's
geometry. Reported:
  B vs A FAST   what --remote-offset-us should be (added to the current value 0 here)
  A SLOW vs A FAST   the exposure-time model's error (0 if "middle of exposure" holds)
Needs fastcam running on the Pi 3B (fastcam.sh 0 -K) and the sync pulse; no tracker running.

usage: timing_check.py [--freq 2] [--amp 0.6] [--seconds 12] [--axis 0]
"""
import argparse
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
import dual_core as dc  # noqa: E402
from follow3d_crop import Commander, TrackGalvo  # noqa: E402
from follow3d_dual import DualStream, Laser  # noqa: E402
from uart_check import open_port  # noqa: E402


def fit_phase(t, u, w):
    """Phase (rad) and amplitude of the fundamental; also the residual RMS."""
    X = np.c_[np.ones_like(t), np.sin(w * t), np.cos(w * t), np.sin(2 * w * t), np.cos(2 * w * t), t - t.mean()]
    c, *_ = np.linalg.lstsq(X, u, rcond=None)
    res = u - X @ c
    return math.atan2(c[2], c[1]), math.hypot(c[1], c[2]), float(np.sqrt(np.mean(res ** 2))), c


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--freq", type=float, default=2.0)
    ap.add_argument("--amp", type=float, default=0.6, help="V around 5 V")
    ap.add_argument("--axis", type=int, default=0, help="galvo x code index moved (0: galvo.x)")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--band", type=int, default=160, help="acam -T band height")
    ap.add_argument("--peer-host", default="192.168.1.94")
    a = ap.parse_args()
    w = 2 * math.pi * a.freq

    cam = subprocess.Popen([os.path.join(HERE, "acam"), "-T", str(a.band), "-C", "5006", "-k", "0"],
                           stdout=subprocess.PIPE, bufsize=0)
    sfd = open_port("/dev/ttyAMA0", 3000000)
    clock = dc.ClockMap(remote_offset_us=0.0)
    stream = DualStream(cam, 5005, sfd, clock)
    cmd = Commander(5006, a.peer_host, sfd)
    galvo = TrackGalvo()
    laser = Laser(26, always=True)
    galvo.move(5.0, 5.0)
    F = dc.Fusion.__new__(dc.Fusion)            # only frame_t: local camera A, the clock
    F.local, F.clock = "A", clock
    rec = {"A_fast": [], "A_slow": [], "B": []}
    try:
        for _ in range(3):
            cmd.a("sweep")
        # 1. camera B's dot row, then its band fixed there; camera A learns and finds the dot itself
        vB, t_end, fixed = [], time.monotonic() + 15, False
        for c, fr, now in stream.events():
            if time.monotonic() > t_end:
                sys.exit(f"no laser dot: camera B rows {vB[:5]}, camera A spot lines seen: "
                         f"{stream.last_spot['A'] is not None}")
            if c == "B" and fr["sst"] == 0 and not fixed:
                vB.append(fr["sv"])
                if len(vB) >= 5:
                    y0 = int(round(np.median(vB))) - 32
                    for _ in range(3):
                        cmd.a(f"band {max(0, y0)} 64")
                    fixed = True
                    print(f"camera B: dot at row {np.median(vB):.1f}, band fixed at {y0}..{y0 + 64}", file=sys.stderr)
            if fixed and stream.last_spot["A"] is not None and stream.last_spot["B"] is not None:
                break
        print(f"dot seen in both; sine {a.freq:g} Hz +-{a.amp:g} V for {a.seconds:g} s (laser on)", file=sys.stderr)
        # 2. the sine
        t0 = time.monotonic_ns() // 1000
        last_move = 0
        for c, fr, now in stream.events():
            tn = time.monotonic_ns() // 1000
            if tn - last_move >= 1000:
                x = 5.0 + a.amp * math.sin(w * (tn - t0) / 1e6)
                galvo.move(x, 5.0) if a.axis == 0 else galvo.move(5.0, x)
                last_move = tn
            if fr is not None and fr["sst"] == 0 and tn - t0 > 1e6:     # 1 s to settle into the sine
                t = F.frame_t(fr, c)
                if t is not None:
                    if c == "A":
                        rec["A_slow" if fr["h"] >= 800 else "A_fast"].append((t, fr["su"] / 2, fr["sv"] / 2, fr.get("flag", 0)))
                    else:
                        rec["B"].append((t, fr["su"], fr["sv"], 0))
            if tn - t0 > (a.seconds + 1) * 1e6:
                break
    finally:
        laser.close()
        cam.terminate()
        galvo.move(5.0, 5.0)
        galvo.close()
        cmd.a("band auto")
        cam.wait()
    print(f"frames with the dot: A FAST {len(rec['A_fast'])}, A SLOW {len(rec['A_slow'])}, B {len(rec['B'])}; "
          f"camera B frames mapped by extrapolated edges {clock.n_extrap}", file=sys.stderr)
    ph = {}
    tref = None
    for k, v in rec.items():
        if len(v) < 50:
            print(f"{k}: too few frames ({len(v)})")
            continue
        arr = np.array(v, float)
        tref = arr[0, 0] if tref is None else tref
        p, amp, r, _ = fit_phase((arr[:, 0] - tref) / 1e6, arr[:, 1], w)
        ph[k] = p
        print(f"{k:7s} n {len(arr):5d}  amplitude {amp:6.2f} px (640x400)  residual {r:.3f} px  "
              f"row {np.median(arr[:, 2]):.1f}")

    def dt(x, y):           # how much later camera x's frame times run than y's (us): x sees the phase late
        d = (ph[x] - ph[y] + math.pi) % (2 * math.pi) - math.pi
        return -d / w * 1e6
    if "B" in ph and "A_fast" in ph:
        d = dt("B", "A_fast")
        print(f"\nB vs A FAST: camera B's mapped frame times are {d:+.0f} us off (offset 0 used)  ->  "
              f"--remote-offset-us {-d:+.0f} would line them up (current default -160)")
    if "A_slow" in ph and "A_fast" in ph:
        print(f"A SLOW vs A FAST: {dt('A_slow', 'A_fast'):+.0f} us (0 = the middle-of-exposure model holds)")
    if "A_slow" in ph and "B" in ph:
        print(f"A SLOW vs B: {dt('A_slow', 'B'):+.0f} us")


if __name__ == "__main__":
    main()
