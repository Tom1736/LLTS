#!/usr/bin/env python3
"""Measure the time between the two cameras' exposures, optically. Runs on the Pi 4B.

Both cameras watch the same laser spot while the galvo sweeps it back and forth at constant
speed, with a short exposure (-e lines, default 10 = 80 us) so the spot is sharp. If camera B
(this Pi) exposes dt later than camera A (Pi 3B), it sees the spot further along its path:
    u_B - g(u_A) = speed_B * dt_spot
g maps camera A's spot position to camera B's for a spot at rest (fitted first from a few
static galvo positions), speed_B is the spot's speed in camera B (from B's neighbouring frames).
Rolling shutter: each row starts LINE_US later, so the difference of the frame starts is
    dt_frame = dt_spot - (row_B - row_A) * LINE_US.
Forward and backward sweeps give opposite signs for any error of g; their mean cancels it.
The software estimate (difference of the sync loop's phase errors, e_us) is printed too.

Camera A must run  aimcam -e <same> -t /dev/ttyAMA0 -u <Pi 4B>:5005  on the Pi 3B (frame sync on).
Laser on, spot on a surface both cameras see; the beam sweeps +-span V around the centre.

usage: sync_check.py [--expo LINES] [--span V] [--rate V_PER_S] [--duration S] [--axis 0|1]
"""
import argparse
import os
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from follow3d import SYNC_OFFSET_US, Stream, TrackGalvo  # noqa: E402
from stereo_pair import Pairer  # noqa: E402
from uart_check import open_port  # noqa: E402

LINE_US = 1530 / 192.0          # line time of the 640x400 mode, us (aimcam.c LINE_US)


def collect(it, t_from_us, dur_s):
    """Pairs whose own frame started after t_from_us, with the spot found in both, for dur_s."""
    out, t_end = [], time.monotonic() + dur_s
    for o, p, now in it:
        if o is not None and o["ts"] > t_from_us and o["sst"] == 0 and p["sst"] == 0:
            out.append((o, p))
        if time.monotonic() > t_end:
            break
    return out


def q(v, f):
    return float(np.percentile(v, f)) if len(v) else float("nan")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--expo", type=int, default=10, help="exposure, lines (both cameras must use the same)")
    ap.add_argument("--span", type=float, default=1.5, help="sweep 5 +- span V")
    ap.add_argument("--rate", type=float, default=20.0, help="sweep speed, V/s")
    ap.add_argument("--duration", type=float, default=20.0, help="s of sweeping")
    ap.add_argument("--axis", type=int, default=1, help="DAC channel to sweep (1 = horizontal mirror M1)")
    ap.add_argument("--sync-offset-us", type=float, default=SYNC_OFFSET_US,
                    help="this Pi's sync target shift (aimcam -O), as follow3d.py uses it")
    ap.add_argument("--peer", type=int, default=5005)
    ap.add_argument("--serial", default="/dev/ttyAMA0")
    ap.add_argument("--log", default=os.path.expanduser(f"~/runs/sync_check_{time.strftime('%Y%m%d_%H%M%S')}.csv"))
    a = ap.parse_args()
    lo, hi = 5.0 - a.span, 5.0 + a.span

    cam = subprocess.Popen([os.path.join(HERE, "aimcam"), "-e", str(a.expo), "-k", "1", "-O", f"{a.sync_offset_us:g}"],
                           stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    sfd = open_port(a.serial, 3000000) if a.serial else -1
    stream = Stream(cam, Pairer(a.peer), sfd)
    it = stream.pairs()
    galvo = TrackGalvo()
    stop = threading.Event()

    def at(v):                                  # DAC (x, y) with the swept channel at v
        return (v, 5.0) if a.axis == 0 else (5.0, v)

    try:
        t_end = time.monotonic() + 15
        for o, p, now in it:                    # background learned, both cameras locked
            if o is not None:
                break
            if time.monotonic() > t_end:
                pr = stream.pairer
                sys.exit(f"no paired frames within 15 s (own frames {stream.n_own}, camera A frames {pr.n_peer} "
                         f"{dict(pr.n_via)}, damaged UART lines {stream.n_serial_bad}; waiting: own {len(pr.own)}, "
                         f"A {len(pr.peer)}, own locked {sum(f['locked'] for f in pr.own)}, "
                         f"A locked {sum(f['locked'] for f in pr.peer)}): is aimcam running on the Pi 3B "
                         f"(-t /dev/ttyAMA0), the pulse on?")
        print(f"paired frames arrive; exposure {a.expo} lines ({a.expo * LINE_US:.0f} us); camera B's sync target "
          f"shifted {a.sync_offset_us:+g} us", file=sys.stderr)

        # 1. static: spot positions in both cameras at rest, approached from below
        stat = []
        for v in np.linspace(lo, hi, 7):
            galvo.move(*at(max(v - 0.3, 0.0)))
            galvo.move(*at(v))
            rows = collect(it, time.monotonic_ns() // 1000 + 40_000, 0.4)
            if len(rows) < 5:
                print(f"  {v:.2f} V: spot in both cameras in only {len(rows)} frames", file=sys.stderr)
                continue
            m = np.median([(p["su"], p["sv"], o["su"], o["sv"]) for o, p in rows], 0)
            stat.append(m)
            print(f"  {v:.2f} V at rest: A {m[0]:7.2f} {m[1]:7.2f}  B {m[2]:7.2f} {m[3]:7.2f}  ({len(rows)} frames)",
                  file=sys.stderr)
        if len(stat) < 5:
            sys.exit("spot not seen in both cameras at enough positions: laser on? surface in view?")
        stat = np.array(stat)
        k = 0 if np.ptp(stat[:, 2]) >= np.ptp(stat[:, 3]) else 1    # image axis the spot moves along
        g = np.polyfit(stat[:, k], stat[:, 2 + k], 2)               # A -> B, spot at rest
        res = stat[:, 2 + k] - np.polyval(g, stat[:, k])
        name = "uv"[k]
        print(f"spot moves along {name}: {np.ptp(stat[:, 2 + k]) / (hi - lo):.1f} px/V in camera B; "
              f"A->B fit residual {np.abs(res).max():.3f} px", file=sys.stderr)

        # 2. sweep (thread) while the pairs are recorded
        galvo.move(*at(lo))
        period = 2 * (hi - lo) / a.rate

        def sweep():
            t0 = time.monotonic()
            while not stop.is_set():
                ph = ((time.monotonic() - t0) % period) / period
                galvo.move(*at(lo + (hi - lo) * (2 * ph if ph < 0.5 else 2 - 2 * ph)))
                time.sleep(0.0005)

        th = threading.Thread(target=sweep, daemon=True)
        th.start()
        rows = collect(it, 0, a.duration)
        stop.set()
        th.join()
    finally:
        stop.set()
        cam.terminate()
        cam.wait()
        try:
            galvo.move(5.0, 5.0)
        finally:
            galvo.close()

    # 3. analysis
    rows.sort(key=lambda op: op[0]["ts"])
    ts = np.array([o["ts"] for o, p in rows], float)
    cA = np.array([p["su" if k == 0 else "sv"] for o, p in rows])
    cB = np.array([o["su" if k == 0 else "sv"] for o, p in rows])
    rA = np.array([p["sv"] for o, p in rows])
    rB = np.array([o["sv"] for o, p in rows])
    eA = np.array([p["e_us"] for o, p in rows])
    eB = np.array([o["e_us"] for o, p in rows])
    out = []
    for i in range(1, len(rows) - 1):
        d1, d2 = ts[i] - ts[i - 1], ts[i + 1] - ts[i]
        if not (5_000 < d1 < 15_000 and 5_000 < d2 < 15_000):
            continue                               # neighbours must be the adjacent frames
        s1, s2 = (cB[i] - cB[i - 1]) / d1, (cB[i + 1] - cB[i]) / d2   # px/us before and after
        if s1 * s2 <= 0 or abs(s1 - s2) > 0.15 * abs(s1 + s2) / 2:
            continue                               # turning point or uneven speed
        speed = (cB[i + 1] - cB[i - 1]) / (ts[i + 1] - ts[i - 1])     # px/us in camera B
        dt_spot = (cB[i] - np.polyval(g, cA[i])) / speed
        out.append((np.sign(speed), dt_spot - (rB[i] - rA[i]) * LINE_US, dt_spot, speed * 1e3,
                    rB[i] - rA[i], eB[i] - eA[i]))
    out = np.array(out)
    with open(a.log, "w") as f:
        f.write("dir,dt_frame_us,dt_spot_us,speed_px_per_ms,row_B_minus_A,e_B_minus_e_A_us\n")
        for r in out:
            f.write(",".join(f"{x:.3f}" for x in r) + "\n")
    if not len(out):
        sys.exit(f"no usable sweep frames out of {len(rows)} pairs")
    fwd, bwd = out[out[:, 0] > 0, 1], out[out[:, 0] < 0, 1]
    print(f"\n{len(rows)} pairs with the spot in both cameras, {len(out)} at steady speed "
          f"(median {np.median(np.abs(out[:, 3])):.0f} px/ms in camera B); rows B-A median {np.median(out[:, 4]):+.1f} "
          f"({np.median(out[:, 4]) * LINE_US:+.0f} us of rolling shutter, corrected)")
    for nm, v in (("forward ", fwd), ("backward", bwd)):
        if len(v):
            print(f"  {nm} sweeps: camera B starts {np.median(v):+7.1f} us after camera A "
                  f"(n {len(v)}, spread p5..p95 {q(v, 5):+.0f}..{q(v, 95):+.0f} us, std err {np.std(v) / np.sqrt(len(v)):.1f} us)")
    if len(fwd) and len(bwd):
        print(f"=> frame start of camera B (Pi 4B) - camera A (Pi 3B): {(np.median(fwd) + np.median(bwd)) / 2:+.1f} us "
              f"(mean of both directions; half their difference, {abs(np.median(fwd) - np.median(bwd)) / 2:.1f} us, "
              f"is the A->B mapping error it cancels)")
    e = out[:, 5]
    print(f"   software estimate (sync loop phase errors e_B - e_A): median {np.median(e):+.1f} us, "
          f"p5..p95 {q(e, 5):+.1f}..{q(e, 95):+.1f} us")
    print(f"log {a.log}")


if __name__ == "__main__":
    main()
