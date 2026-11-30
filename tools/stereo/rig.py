"""Drive the rig from the Mac: galvo moves on the Pi 4B, frames from both Pis, spot detection.

Pi 4B (192.168.1.88): right camera = camera B, galvo DAC (tools/dac/move.py, slew-limited).
Pi 3B (192.168.1.94): left camera = camera A, the reference camera of the calibration.

Every frame is 1280x800, raw Y plane (lossless), fixed exposure and gain 1, taken on both Pis at
the same time. Frames are kept, and each run writes a CSV with one row per capture, so any
analysis can be redone from disk.

usage (CLI): python3 rig.py <out_dir> <plan.csv> [--shutter us]
  plan.csv: one "dac_x,dac_y,tag" per line (volts, 0-10 V range; tag is free text)
"""
import csv
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from spot import find_spot  # noqa: E402

PI4 = ["ssh", "-o", "BatchMode=yes", "-o", "HostName=192.168.1.88", "pi4"]
PI3 = ["ssh", "-o", "BatchMode=yes", "pi3"]
W, H = 1280, 800


def move(vx, vy):
    subprocess.run(PI4 + [f"cd ~/llts/tools/dac && python3 move.py {vx:.4f} {vy:.4f}"],
                   check=True, stdout=subprocess.DEVNULL)


def _cap_cmd(shutter):
    return ("mkdir -p ~/llts/frames && cd ~/llts/frames && rpicam-still -n --immediate "
            f"--width {W} --height {H} --shutter {shutter} --gain 1 --awbgains 1,1 -e yuv420 "
            f"-o g.yuv 2>/dev/null && head -c {W * H} g.yuv")


def capture(shutter=2000):
    """One frame from each camera, taken at the same time. Returns (img_A, img_B)."""
    procs = [subprocess.Popen(h + [_cap_cmd(shutter)], stdout=subprocess.PIPE) for h in (PI3, PI4)]
    out = [p.communicate()[0] for p in procs]
    if any(p.returncode for p in procs) or any(len(o) != W * H for o in out):
        raise RuntimeError("capture failed")
    return [np.frombuffer(o, np.uint8).reshape(H, W) for o in out]


FIELDS = ["i", "t", "tag", "dac_x", "dac_y", "uA", "vA", "uB", "vB",
          "peakA", "peakB", "areaA", "areaB", "satA", "satB", "ambA", "ambB"]


def run(out, plan, shutter=2000, park=(5.0, 5.0), save_frames=True):
    """plan: list of (dac_x, dac_y, tag). Moves to each, captures, detects. Returns rows."""
    os.makedirs(out, exist_ok=True)
    rows = []
    with open(f"{out}/spots.csv", "w", newline="") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        try:
            for i, (vx, vy, tag) in enumerate(plan):
                move(vx, vy)
                a, b = capture(shutter)
                if save_frames:
                    a.tofile(f"{out}/{i:04d}_A.y")
                    b.tofile(f"{out}/{i:04d}_B.y")
                sa, sb = find_spot(a), find_spot(b)
                r = dict(i=i, t=round(time.time(), 3), tag=tag, dac_x=vx, dac_y=vy)
                for k, s in (("A", sa), ("B", sb)):
                    if s:
                        r.update({f"u{k}": round(s["x"], 3), f"v{k}": round(s["y"], 3),
                                  f"peak{k}": s["peak"], f"area{k}": s["area"],
                                  f"sat{k}": s["saturated"], f"amb{k}": round(s["ambiguity"], 3)})
                w.writerow(r)
                f.flush()
                rows.append(r)
                print(f"\r{i + 1}/{len(plan)} {tag:12s} A={'ok' if sa else '--'} "
                      f"B={'ok' if sb else '--'}", end="", flush=True)
            print()
        finally:
            if park:
                move(*park)
    return rows


def load(out):
    with open(f"{out}/spots.csv") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        for k in r:
            if k != "tag":
                r[k] = float(r[k]) if r[k] not in ("", None) else np.nan
    return rows


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("plan")
    ap.add_argument("--shutter", type=int, default=2000)
    a = ap.parse_args()
    plan = [(float(x), float(y), t) for x, y, t in csv.reader(open(a.plan))]
    run(a.out, plan, a.shutter)
