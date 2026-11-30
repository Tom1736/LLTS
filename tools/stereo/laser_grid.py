"""Sweep the galvo over a grid, find the laser spot in both cameras and triangulate it.

Runs on the Mac. Pi 4B (right camera, galvo DAC) and Pi 3B (left camera) over SSH.
At each grid point: move the galvo (tools/dac/move.py on the Pi 4, slew-limited), take one
1280x800 frame on both Pis at the same time (2 ms, gain 1, Y plane only, lossless), detect the
spot (spot.py) and triangulate it with the nominal CAD stereo model (stereo.py).
Ends with a plane fit through all points: for a flat wall the residual is the 3D noise.

usage: python3 laser_grid.py [--lo 3] [--hi 7] [--step 1] [--out DIR]
       python3 laser_grid.py --analyze DIR        (only re-run detection on saved frames)
Frames go to DIR/L_<vx>_<vy>.y and R_<vx>_<vy>.y (raw 8-bit, 800 rows x 1280).
"""
import argparse
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from spot import find_spot          # noqa: E402
from stereo import triangulate      # noqa: E402

PI4 = ["ssh", "-o", "BatchMode=yes", "-o", "HostName=192.168.1.88", "pi4"]
PI3 = ["ssh", "-o", "BatchMode=yes", "pi3"]
CAP = ("mkdir -p ~/llts/frames && cd ~/llts/frames && rpicam-still -n --immediate --width 1280 "
       "--height 800 --shutter 2000 --gain 1 --awbgains 1,1 -e yuv420 -o g.yuv 2>/dev/null "
       "&& head -c 1024000 g.yuv")
GALVO_EXIT = np.array([0.0, 0.0, -30.0])


def move(vx, vy):
    subprocess.run(PI4 + [f"cd ~/llts/tools/dac && python3 move.py {vx} {vy}"], check=True,
                   stdout=subprocess.DEVNULL)


def capture(out, vx, vy):
    procs = [(p, subprocess.Popen(host + [CAP], stdout=open(f"{out}/{p}_{vx:g}_{vy:g}.y", "wb")))
             for p, host in (("L", PI3), ("R", PI4))]
    for _, pr in procs:
        if pr.wait():
            raise RuntimeError("capture failed")


def analyze(out, grid):
    rows = []
    print(" DACx DACy |  left u     v  |  right u    v  |     X      Y      Z  (mm) | ray gap")
    for vx, vy in grid:
        s = {}
        for p in "LR":
            img = np.fromfile(f"{out}/{p}_{vx:g}_{vy:g}.y", np.uint8).reshape(800, 1280)
            s[p] = find_spot(img)
        if not s["L"] or not s["R"]:
            print(f" {vx:4g} {vy:4g} | no spot in {'left' if not s['L'] else 'right'}")
            continue
        P, gap, _ = triangulate((s["L"]["x"], s["L"]["y"]), (s["R"]["x"], s["R"]["y"]))
        rows.append((vx, vy, *P))
        print(f" {vx:4g} {vy:4g} | {s['L']['x']:7.2f} {s['L']['y']:6.2f} | {s['R']['x']:7.2f} "
              f"{s['R']['y']:6.2f} | {P[0]:6.1f} {P[1]:6.1f} {P[2]:6.1f} | {gap:5.1f}")
    rows = np.array(rows)
    if len(rows) >= 3:
        P = rows[:, 2:5]
        c = P.mean(0)
        n = np.linalg.svd(P - c)[2][2]
        n *= np.sign(n[2])
        res = (P - c) @ n
        print(f"plane: normal {n.round(3)}, distance {abs(c @ n):.1f} mm from the lens midpoint, "
              f"tilt {np.degrees(np.arctan2(n[1], n[2])):.1f} deg (pitch) "
              f"{np.degrees(np.arctan2(n[0], n[2])):.1f} deg (yaw), "
              f"flatness RMS {res.std():.2f} mm")
    np.savetxt(f"{out}/points.csv", rows, delimiter=",", fmt="%.3f",
               header="dac_x,dac_y,X_mm,Y_mm,Z_mm (head frame: X right, Y down, Z forward)")
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--lo", type=float, default=3.0, help="lowest DAC volts (0-10 V range)")
    ap.add_argument("--hi", type=float, default=7.0, help="highest DAC volts")
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--analyze", metavar="DIR", help="re-run detection on a saved sweep")
    a = ap.parse_args()
    vals = np.round(np.arange(a.lo, a.hi + 1e-9, a.step), 3)
    grid = []
    for j, vy in enumerate(vals):                       # snake order, short galvo moves
        for vx in (vals if j % 2 == 0 else vals[::-1]):
            grid.append((float(vx), float(vy)))
    if a.analyze:
        analyze(a.analyze, sorted(grid, key=lambda g: (g[1], g[0])))
        return
    out = a.out or time.strftime("recordings/laser_grid_%Y%m%d_%H%M%S")
    os.makedirs(out, exist_ok=True)
    try:
        for i, (vx, vy) in enumerate(grid):
            move(vx, vy)
            capture(out, vx, vy)
            print(f"\r{i + 1}/{len(grid)}", end="", flush=True)
        print()
    finally:
        move(5, 5)                                      # park at the centre (galvo 0 V)
    analyze(out, sorted(grid, key=lambda g: (g[1], g[0])))


if __name__ == "__main__":
    main()
