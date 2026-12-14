"""Measurement campaign for the galvo calibration and its variability, one command, ~3-4 min.

Runs (each in its own directory, raw data only; analysis: analyse_campaign.py):
  grid     step 2 data: 9x9 codes over DAC 1-9 V, every code reached from all four diagonal
           directions (a pre-point 0.5 V away), so the hysteresis is known for every point
  holdout  40 random codes in random order, not used in the fit (the step 2 check)
  hyst     hysteresis vs step size: at 3 codes, per axis, steps of 0.02-2 V away and back
           from both sides; the other axis stays put (crosstalk)
  settle   step response at 640x400 / ~230 fps: steps of 0.1-4 V per axis, 250 ms each
  static   8 s at the centre reached from below, 8 s reached from above (noise, drift)
  step3    the 5-code re-zero sequence (step 3), repeated 5 times
  range    5x5 over the full DAC 0-10 V, to see the whole scan field in both cameras
  grid2    the grid once more, one approach only: drift over the campaign
A laser check runs before every run and stops the campaign if the spot is missing or dim.

usage: python3 campaign.py [--out DIR] [--only grid,holdout,...] [--deploy] [--shutter-full us] [--shutter-half us]
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fastrig  # noqa: E402

GRID = np.arange(1.0, 9.01, 1.0)
APPROACH = {"g--": (-1, -1), "g-+": (-1, +1), "g+-": (+1, -1), "g++": (+1, +1)}
PRE_V, PRE_MS, DWELL_MS = 0.5, 40, 120


def snake(vals):
    out = []
    for j, vy in enumerate(vals):
        for vx in (vals if j % 2 == 0 else vals[::-1]):
            out.append((float(vx), float(vy)))
    return out


def plan_grid(approaches=APPROACH):
    plan = []
    for tag, (sx, sy) in approaches.items():
        for vx, vy in snake(GRID):
            plan.append((vx + sx * PRE_V, vy + sy * PRE_V, PRE_MS, "pre"))
            plan.append((vx, vy, DWELL_MS, tag))
    return plan


def plan_holdout(n=40, seed=11):
    rng = np.random.default_rng(seed)
    return [(float(x), float(y), 150, "h") for x, y in rng.uniform(1.5, 8.5, (n, 2)).round(3)]


def plan_hyst(codes=((5.0, 5.0), (3.0, 3.0), (7.0, 7.0)), amps=(0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0), reps=2):
    plan = []
    for cx, cy in codes:
        for axis in (0, 1):
            plan.append((cx, cy, 150, "hy_start"))
            for a in amps:
                for _ in range(reps):
                    for sgn, frm in ((+1, "from+"), (-1, "from-")):
                        away = (cx + sgn * a, cy) if axis == 0 else (cx, cy + sgn * a)
                        plan.append((*away, 80, "away"))
                        plan.append((cx, cy, 150, f"hy_{cx:g}_{cy:g}_ch{axis}_{a:g}_{frm}"))
    return plan


def plan_settle(amps=(0.1, 0.5, 1.0, 2.0, 4.0), reps=2):
    plan = [(5.0, 5.0, 250, "st_start")]
    for axis in (0, 1):
        for a in amps:
            for _ in range(reps):
                tgt = (5.0 + a, 5.0) if axis == 0 else (5.0, 5.0 + a)
                plan.append((*tgt, 250, f"st_ch{axis}_{a:g}_up"))
                plan.append((5.0, 5.0, 250, f"st_ch{axis}_{a:g}_down"))
    return plan


def plan_static():
    return [(4.5, 4.5, 100, "pre"), (5.0, 5.0, 8000, "static_lo"),
            (5.5, 5.5, 100, "pre"), (5.0, 5.0, 8000, "static_hi")]


def plan_step3(reps=5):
    plan = []
    for _ in range(reps):
        for vx, vy in ((5, 5), (3, 3), (7, 3), (3, 7), (7, 7)):
            plan.append((vx - PRE_V, vy - PRE_V, PRE_MS, "pre"))
            plan.append((float(vx), float(vy), 150, "s3"))
    return plan


def plan_range():
    return [(x, y, 150, "r") for x, y in snake(np.linspace(0, 10, 5))]


RUNS = {
    "grid": (plan_grid, "full", 2000),
    "holdout": (plan_holdout, "full", 2000),
    "hyst": (plan_hyst, "full", 2000),
    "settle": (plan_settle, "half", 4000),
    "static": (plan_static, "full", 2000),
    "step3": (plan_step3, "full", 2000),
    "range": (plan_range, "full", 2000),
    "grid2": (lambda: plan_grid({"g--": (-1, -1)}), "full", 2000),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=time.strftime("recordings/calib-%Y-%m-%d-fast"))
    ap.add_argument("--only", default=",".join(RUNS))
    ap.add_argument("--deploy", action="store_true")
    ap.add_argument("--shutter-full", type=int, help="exposure in us for the 1280x800 runs (default 2000)")
    ap.add_argument("--shutter-half", type=int, help="exposure in us for the 640x400 run (default 4000)")
    a = ap.parse_args()
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
    out = a.out if os.path.isabs(a.out) else os.path.join(root, a.out)
    if a.deploy:
        fastrig.deploy()
    # 2026-12-14: the campaign sets up the Pis itself: live views and trackers off (they hold the
    # cameras), the 10 Hz pulse off (its GPIO18 carries the rig's clock bursts), laser on (GPIO 26 on
    # the Pi 4B, high = on); the laser goes off again however the campaign ends
    import subprocess
    free = 'pkill -f "[l]ive.py"; pkill rpicam-vid; pkill -f "[f]ollow3d"; for c in acam fastcam aimcam_crop; do pkill -x $c; done; true'
    subprocess.run(fastrig.PI3 + [free], check=False)
    subprocess.run(fastrig.PI4 + [free + "; sudo ~/llts/tools/sync/pulse.sh stop > /dev/null; pinctrl set 26 op dh"], check=True)
    print("laser ON (GPIO 26 on the Pi 4B), sync pulse stopped: keep people out of the beam (about +-20 deg)")
    try:
        return run_all(a, out)
    finally:
        subprocess.run(fastrig.PI4 + ["pinctrl set 26 op dl"], check=False)
        print("laser off. The tracker's start script starts the sync pulse again.")


def run_all(a, out):
    for name in a.only.split(","):
        make, mode, shutter = RUNS[name]
        shutter = (a.shutter_full if mode == "full" else a.shutter_half) or shutter
        plan = make()
        secs = sum(p[2] for p in plan) / 1e3
        print(f"\n=== {name}: {len(plan)} steps, {secs:.0f} s of galvo time, {mode}, {shutter} us")
        ok, msg = fastrig.preflight(mode, shutter)
        print(msg)
        if not ok:
            print("laser check failed: campaign stopped. Fix the laser/exposure and rerun with --only "
                  + ",".join(list(RUNS)[list(RUNS).index(name):]))
            return 1
        t0 = time.time()
        res = fastrig.run(plan, os.path.join(out, name), mode=mode, shutter=shutter)
        s = fastrig.summary(res)
        open(os.path.join(out, name, "summary.txt"), "w").write(s + "\n")
        print(s)
        print(f"run took {time.time() - t0:.0f} s")
    print(f"\nall data in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
