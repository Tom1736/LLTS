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
Camera A's frames are fitted by subset: the reference is its settled FAST frames (settling flag 0, not
the first frame after a FAST <-> SLOW switch); SLOW frames settled / flagged / by position after the
switch, and without dual_core.SLOW_FIX_US. --save keeps every frame with the dot for offline fits.
Needs fastcam running on the Pi 3B (fastcam.sh 0 -K) and the sync pulse; no tracker running.

usage: timing_check.py [--freq 2] [--amp 0.6] [--seconds 12] [--axis 0]
"""
import argparse
import inspect
import math
import multiprocessing as mp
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


def sine_drive(freq, amp, axis, cx, cy, stop, stats, period_us=500):
    """Child process: the galvo on the sine at a fixed update rate, whatever the cameras do. (Moving it
    from the frame-event loop, as before 2026-12-15, updated it every ~1.2 ms in camera A's FAST bands
    but only every ~3 ms in its SLOW frames, so the dot's lag behind the sine depended on camera A's
    mode and biased the comparison of frame subsets by ~250 us.) Writes the DAC directly (no position
    file); the parent centres the galvo through TrackGalvo once this has stopped."""
    import gp8403
    dac = gp8403.GP8403(range_volts=10)
    w = 2 * math.pi * freq
    t0 = time.monotonic_ns()
    nxt, last, n, gmax = t0, t0, 0, 0
    try:
        while not stop.is_set():
            now = time.monotonic_ns()
            s = amp * math.sin(w * (now - t0) / 1e9)
            if axis == 0:
                dac.set_xy(cx + s, cy)
            else:
                dac.set_xy(cx, cy + s)
            dac.refresh_range()
            n, gmax, last = n + 1, max(gmax, now - last), now
            nxt += period_us * 1000
            d = nxt - time.monotonic_ns()
            if d > 0:
                time.sleep(d / 1e9)
            else:
                nxt = time.monotonic_ns()
    finally:
        dac.close()
        stats[0], stats[1], stats[2] = n, (last - t0) / max(n, 1) / 1e3, gmax / 1e3


def fit_phase(t, u, w):
    """Phase (rad) and amplitude of the fundamental; also the residual RMS."""
    X = np.c_[np.ones_like(t), np.sin(w * t), np.cos(w * t), np.sin(2 * w * t), np.cos(2 * w * t), t - t.mean()]
    c, *_ = np.linalg.lstsq(X, u, rcond=None)
    res = u - X @ c
    return math.atan2(c[2], c[1]), math.hypot(c[1], c[2]), float(np.sqrt(np.mean(res ** 2))), c


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--freq", type=float, default=2.0)
    ap.add_argument("--amp", type=float, default=0.6, help="V around the centre")
    ap.add_argument("--centre", type=float, nargs=2, default=[5.0, 5.0], metavar=("X", "Y"),
                    help="galvo DAC volts the sine runs around (default 5 5); e.g. where camera A's SLOW frames"
                    " see the dot at their normal gain")
    ap.add_argument("--axis", type=int, default=0, help="galvo x code index moved (0: galvo.x)")
    ap.add_argument("--seconds", type=float, default=12.0)
    ap.add_argument("--band", type=int, default=160, help="acam -T band height")
    ap.add_argument("--peer-host", default="192.168.1.94")
    ap.add_argument("--acam", default="", help="extra acam options, e.g. '-j 24' (SLOW gain: at the default 64 "
                    "the 9.75 ms dot can be too big for the spot detector, status 2)")
    ap.add_argument("--save", help="write every frame with the dot as JSON lines here (offline fits)")
    a = ap.parse_args()
    w = 2 * math.pi * a.freq

    cam = subprocess.Popen([os.path.join(HERE, "acam"), "-T", str(a.band), "-C", "5006", "-k", "0"] + a.acam.split(),
                           stdout=subprocess.PIPE, bufsize=0)
    sfd = open_port("/dev/ttyAMA0", 3000000)
    clock = dc.ClockMap(remote_offset_us=0.0)
    stream = DualStream(cam, 5005, sfd, clock)
    cmd = Commander(5006, a.peer_host, sfd)
    galvo = TrackGalvo()
    laser = Laser(26, always=True)
    galvo.move(*a.centre)
    F = dc.Fusion.__new__(dc.Fusion)            # only frame_t: local camera A, the clock
    F.local, F.clock = "A", clock
    rec = {"A_fast": [], "A_slow": [], "B": []}
    rows = []                                   # every frame with the dot, for --save
    pos, last_slow = 0, None                    # camera A: frame number since its last FAST <-> SLOW switch
    stop_drive, drive_stats, drive = mp.Event(), mp.Array("d", 3), None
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
        # 2. the sine, from its own process at a fixed rate
        drive = mp.Process(target=sine_drive, args=(a.freq, a.amp, a.axis, *a.centre, stop_drive, drive_stats), daemon=True)
        drive.start()
        t0 = time.monotonic_ns() // 1000
        for c, fr, now in stream.events():
            tn = time.monotonic_ns() // 1000
            if c == "A" and fr is not None:         # every camera A frame counts, with the dot or not
                slow = fr["h"] >= 800
                pos = pos + 1 if slow == last_slow else 1
                last_slow = slow
            if fr is not None and fr["sst"] == 0 and tn - t0 > 1e6:     # 1 s to settle into the sine
                t = F.frame_t(fr, c)
                if t is not None:
                    # the frame line's flag column (acam: 2 = settling after a switch) is "unc" in parse_dual
                    flag = fr["unc"] if c == "A" else 0
                    p = pos if c == "A" else 0
                    if c == "A":
                        rec["A_slow" if fr["h"] >= 800 else "A_fast"].append((t, fr["su"] / 2, fr["sv"] / 2, flag, p))
                    else:
                        rec["B"].append((t, fr["su"], fr["sv"], 0, 0))
                    rows.append(dict(cam=c, t=t, ts=fr["ts"], expo=fr["expo"], h=fr["h"], y0=fr["y0"], flag=flag,
                                     pos=p, su=fr["su"], sv=fr["sv"], seq=fr["seq"], since=fr["since"], edge=fr["edge"],
                                     g=fr["gain"]))
            if tn - t0 > (a.seconds + 1) * 1e6:
                break
    finally:
        laser.close()
        cam.terminate()
        stop_drive.set()
        if drive is not None:
            drive.join(2)
            if drive.is_alive():
                drive.terminate()
                drive.join()
        galvo.move(*a.centre)
        galvo.close()
        cmd.a("band auto")
        cam.wait()
    print(f"frames with the dot: A FAST {len(rec['A_fast'])}, A SLOW {len(rec['A_slow'])}, B {len(rec['B'])}; "
          f"camera B frames mapped by extrapolated edges {clock.n_extrap}", file=sys.stderr)
    print(f"galvo sine: {drive_stats[0]:.0f} updates, every {drive_stats[1]:.0f} us on average, longest gap "
          f"{drive_stats[2]:.0f} us", file=sys.stderr)
    if a.save:
        import json
        with open(a.save, "w") as f:
            for r in rows:
                f.write(json.dumps(r) + "\n")
        print(f"{len(rows)} frames written to {a.save}", file=sys.stderr)
    # Subsets: camera A's frames by mode, settling flag and position after the last FAST <-> SLOW switch
    # (pos 1 = the first frame in the new mode, whose exposure may still be the old mode's). The
    # reference is camera A's settled FAST frames (flag 0, not the first after a switch).
    # A SLOW times include dual_core's SLOW_FIX_US; "A_slow_nofix" is the same frames without it.
    arrs = {k: np.array(v, float).reshape(-1, 5) for k, v in rec.items()}
    fa, sl = arrs["A_fast"], arrs["A_slow"]
    sl_nofix = sl.copy()
    sl_nofix[:, 0] -= dc.SLOW_FIX_US
    subsets = {
        "A_fast_ref": fa[(fa[:, 3] == 0) & (fa[:, 4] >= 2)],
        "A_fast_all": fa,
        "A_fast_pos1": fa[fa[:, 4] == 1],
        "A_fast_flag2": fa[fa[:, 3] == 2],
        "A_slow_ok": sl[sl[:, 3] == 0],
        "A_slow_all": sl,
        "A_slow_flag2": sl[sl[:, 3] == 2],
        "A_slow_nofix_ok": sl_nofix[sl_nofix[:, 3] == 0],
        "B": arrs["B"],
    }
    for p_ in sorted(set(sl[:, 4].astype(int))):
        subsets[f"A_slow_pos{p_}"] = sl[sl[:, 4] == p_]
    ph = {}
    tref = min((v[0, 0] for v in subsets.values() if len(v)), default=0.0)
    for k, arr in subsets.items():
        if len(arr) < 30:
            print(f"{k:16s} too few frames ({len(arr)})")
            continue
        p, amp, r, _ = fit_phase((arr[:, 0] - tref) / 1e6, arr[:, 1], w)
        ph[k] = p
        print(f"{k:16s} n {len(arr):5d}  amplitude {amp:6.2f} px (640x400)  residual {r:.3f} px  "
              f"row {np.median(arr[:, 2]):.1f}")

    def dt(x, y):           # how much later camera x's frame times run than y's (us): x sees the phase late
        d = (ph[x] - ph[y] + math.pi) % (2 * math.pi) - math.pi
        return -d / w * 1e6
    ref = "A_fast_ref"
    if ref not in ph:
        print("no settled camera A FAST frames: nothing to compare")
        return
    print(f"\nagainst {ref} (us; 0 = on time):")
    for k in ph:
        if k != ref:
            print(f"  {k:16s} {dt(k, ref):+7.0f}")
    if "B" in ph:
        d = dt("B", ref)
        print(f"\nB vs A FAST: camera B's mapped frame times are {d:+.0f} us off (offset 0 used)  ->  "
              f"--remote-offset-us {-d:+.0f} would line them up (current default {inspect.signature(dc.Fusion).parameters['remote_offset_us'].default:+.0f})")
    if "A_slow_ok" in ph:
        print(f"A SLOW (settled) vs A FAST: {dt('A_slow_ok', ref):+.0f} us with SLOW_FIX_US {dc.SLOW_FIX_US:.0f} "
              f"(0 = the exposure model with that correction holds)")
    # The same against camera B's dot path itself (its 300 fps frames, interpolated): no sine model, so
    # the galvo's own dynamics (harmonics, lag) don't enter; only the detection noise. Validated on
    # synthetic data with these frame times (within ~50 us; the sine fit within ~10 us when the dot
    # path is a clean sine).
    B = arrs["B"][np.argsort(arrs["B"][:, 0])]
    if len(B) < 100:
        return
    print("\nagainst camera B's dot path (us; d = the offset that puts camera B's frames on camera A's "
          "model times: all subsets equal = the exposure model holds, A_fast_ref's d = --remote-offset-us):")
    for k, arr in subsets.items():
        if k == "B" or len(arr) < 30:
            continue
        d, r = path_delay(B[:, 0], B[:, 1], arr[:, 0], arr[:, 1])
        print(f"  {k:16s} n {len(arr):5d}  d {d:+7.0f}  residual {r:.3f} px")


def path_delay(tb, ub, t, u):
    """d (us) so that u ~ c0 + c1 U + c2 U^2, U = camera B's dot column at t - d (linear interpolation:
    at 300 fps and the default 2 Hz +-0.6 V its error is < 0.01 px); also the residual RMS."""
    def res(d):
        tt = t - d
        ok = (tt > tb[0]) & (tt < tb[-1])
        U = np.interp(tt[ok], tb, ub)
        X = np.c_[np.ones_like(U), U, U * U]
        c, *_ = np.linalg.lstsq(X, u[ok], rcond=None)
        return float(np.sqrt(np.mean((u[ok] - X @ c) ** 2)))
    grid = np.arange(-8000.0, 8000.5, 50.0)
    d0 = grid[int(np.argmin([res(d) for d in grid]))]
    fine = np.arange(d0 - 60, d0 + 60.5, 1.0)
    rr = [res(d) for d in fine]
    i = int(np.argmin(rr))
    return fine[i], rr[i]


if __name__ == "__main__":
    main()
