#!/usr/bin/env python3
"""Replay a follow3d_dual.py run's frame lines through the fusion (dual_core.Fusion) offline, to
compare calibrations and fusion settings on the same recording. Runs on the PC.

  replay_dual.py RUN [--calib DIR ...] [--gate 16] [--lost-runs 20] [--a-lost-ms 60] [--a-px 1.5] [--b-px 1.0]
                 [--q 1e10] [--init-sv 3000] [--init-sa 3e4] [--reanchor-sv 1500]

RUN: the run's log without extension (~/runs/follow3d_dual_<time>: its .csv and _lines.txt).
The frames go in the order the tracker took them; each frame's arrival time ("now") is the CSV's
t_meas_us + lag_us (frames the tracker couldn't time get the previous one's). Limits: the cameras
did what the recorded run's commands told them (bands, searches), not what this fusion would have
sent, so a setting that changes the commands is judged only on frames the run happened to record.
Prints: time in TRACK, track lengths and why they ended, measurements used / gated per camera.
"""
import argparse
import collections
import csv
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
import dual_core as dc  # noqa: E402
import stereo  # noqa: E402


def replay(run, S, **kw):
    now_of = {}
    for x in csv.DictReader(open(run + ".csv")):
        if x["t_meas_us"] and x["lag_us"]:
            now_of[(x["cam"], int(x["seq"]))] = int(x["t_meas_us"]) + int(x["lag_us"])
    F = dc.Fusion(S, acam_cal="B", local="A", **kw)
    now = None
    segs, cur, why = [], None, collections.Counter()
    per = {c: collections.Counter() for c in "AB"}
    for ln in open(run + "_lines.txt"):
        cam, _, raw = ln.partition("\t")
        fr = dc.parse_dual(raw)
        if fr is None:
            continue
        now = now_of.get((cam, fr["seq"]), now)
        if now is None:
            continue
        mode0 = F.mode
        (F.on_b if cam == "B" else F.on_a)(fr, now)
        row = F.row
        if mode0 == dc.TRACK or F.mode == dc.TRACK:
            c = per[cam]
            c["frames"] += 1
            if row.get("used"):
                c["used"] += 1
            elif row.get("n"):
                c["gated"] += 1
            else:
                c["no blob"] += 1
        if F.mode == dc.TRACK and cur is None:
            cur = [now, now]
        elif F.mode == dc.TRACK:
            cur[1] = now
        elif cur is not None:
            segs.append((cur[1] - cur[0]) / 1e3)
            why[(row.get("event") or "?").split(":")[0] + ": " + (row.get("event") or "").split(":")[-1].strip()[:40]] += 1
            cur = None
    if cur is not None:
        segs.append((cur[1] - cur[0]) / 1e3)
    return np.array(segs), why, per, F.stats


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="the run's log without extension")
    ap.add_argument("--calib", action="append", help="calibration dir(s) to compare (default: follow3d_dual.py's)")
    ap.add_argument("--gate", type=float, default=16.0)
    ap.add_argument("--lost-runs", type=int, default=20)
    ap.add_argument("--a-lost-ms", type=float, default=60.0)
    ap.add_argument("--a-px", type=float, default=1.5)
    ap.add_argument("--b-px", type=float, default=1.0)
    ap.add_argument("--fps", type=float, default=300.0)
    ap.add_argument("--q", type=float, default=1e10, help="filter: white-jerk PSD, mm^2/s^5")
    ap.add_argument("--init-sv", type=float, default=3000.0, help="track start: speed uncertainty, mm/s")
    ap.add_argument("--init-sa", type=float, default=3e4, help="track start: acceleration uncertainty, mm/s^2")
    ap.add_argument("--reanchor-sv", type=float, default=1500.0, help="camera A's first frame: speed uncertainty, mm/s")
    a = ap.parse_args()
    run = a.run[:-4] if a.run.endswith(".csv") else a.run
    for cdir in a.calib or ["calib/galvo-2026-12-15d-fast"]:
        S = stereo.Stereo.from_json(os.path.join(ROOT, cdir, "stereo.json"))
        segs, why, per, st = replay(run, S, gate_nis=a.gate, lost_runs=a.lost_runs, a_lost_us=a.a_lost_ms * 1000,
                                    a_px=a.a_px, b_px=a.b_px, b_period_us=1e6 / a.fps, q=a.q, init_sv=a.init_sv,
                                    init_sa=a.init_sa, reanchor_sv=a.reanchor_sv)
        print(f"== {cdir}")
        if len(segs):
            print(f"   TRACK {segs.sum() / 1e3:.1f} s in {len(segs)} tracks: median {np.median(segs):.0f} ms, "
                  f"90% {np.percentile(segs, 90):.0f} ms, longest {segs.max():.0f} ms")
        else:
            print("   never tracked")
        for c in "AB":
            p = per[c]
            n = max(p["frames"], 1)
            print(f"   camera {c} in TRACK: {p['frames']} frames, used {100 * p['used'] / n:.0f} %, "
                  f"gated {100 * p['gated'] / n:.0f} %, no blob {100 * p['no blob'] / n:.0f} %")
        print("   tracks ended by: " + ", ".join(f"{k} {v}" for k, v in why.most_common(4)))
        print(f"   candidates {st['acq']}, confirmed {st['confirm_ok']}, not confirmed {st['confirm_fail']}")


if __name__ == "__main__":
    main()
