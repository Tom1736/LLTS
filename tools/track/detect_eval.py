#!/usr/bin/env python3
"""Score detector versions on recorded frames (aimcam -W) and extract labelled sets of them.

Ball position per frame (there is no hand labelling): the live detector's ball-sized blobs
(BALL_PX) linked frame to frame give the track; gaps of up to MAX_GAP frames inside it, where
the live detector lost the ball, are filled by linear interpolation. Where v2 finds a blob
within TOL px of that position, its centroid replaces it (ref = "v2").
A detector hits a frame if one of its blobs is within TOL px of the ball.

  detect_eval.py eval <frames dir>...           table per camera: hits by category, false blobs
  detect_eval.py extract <out dir> <frames dir>...   copy the relevant frames + labels.csv

Categories (a frame can have several):
  laser    the ball within SPOT_R px of the laser spot (or of its peak when too big)
  disc     the ball within 15 px of the background's bright mask (where the laser was parked
           while the background was learned)
  lost     the live detector (v1) lost the ball here (position interpolated)
  streak   v2's streak pass (3) fired: a fast ball smeared over its path; check by eye
  hand     the live detector reported a blob over 3000 px (hand, arm, ball held in it)
  noball   no ball, but the frame changed (shadows, laser glow, a person): false-blob material
"""
import csv
import os
import shutil
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import detect_ref as D  # noqa: E402

BALL_PX = (200, 1600)
LINK, MAX_GAP, TOL, FAR = 45, 30, 30, 60


def ball_track(rows):
    track, last = {}, None
    for r in rows:
        s = r["seq"]
        cands = [b for b in r["blobs"] if BALL_PX[0] <= b[2] <= BALL_PX[1]]
        if not cands:
            continue
        if last is not None and s - last[0] <= 3:
            d = [np.hypot(b[0] - last[1], b[1] - last[2]) / (s - last[0]) for b in cands]
            i = int(np.argmin(d))
            if d[i] > LINK:
                continue
        else:
            i = 0
        track[s] = (cands[i][0], cands[i][1])
        last = (s, cands[i][0], cands[i][1])
    return track


def reference(rows):
    """{seq: (u, v, how)}, how = tracked | interpolated."""
    tr = ball_track(rows)
    ref = {s: (u, v, "tracked") for s, (u, v) in tr.items()}
    ts = sorted(tr)
    have = {r["seq"] for r in rows}
    for a, b in zip(ts, ts[1:]):
        n = b - a
        if 1 < n <= MAX_GAP and np.hypot(tr[b][0] - tr[a][0], tr[b][1] - tr[a][1]) <= 8 * n + 60:
            for s in range(a + 1, b):
                if s in have:
                    f = (s - a) / n
                    ref[s] = (tr[a][0] + f * (tr[b][0] - tr[a][0]), tr[a][1] + f * (tr[b][1] - tr[a][1]), "interpolated")
    return ref


def analyse(d):
    """Per recorded frame: ball reference, laser, v1 and v2 blobs, categories."""
    rows = D.load_index(d)
    ref = reference(rows)
    bgs, out = {}, []
    for r in rows:
        if r["bg"] not in bgs:
            raw = D.read_pgm(os.path.join(d, r["bg"]))
            bgs[r["bg"]] = (D.Background(raw, 1), D.Background(raw, 2))
        b1, b2 = bgs[r["bg"]]
        img = D.read_pgm(os.path.join(d, r["file"]))
        sp = D.frame_spot(r, img)
        v1, v2 = D.detect(img, b1, sp), D.detect(img, b2, sp)
        g = ref.get(r["seq"])
        x = dict(row=r, spot=sp, v1=v1, v2=v2, ball=None, how="none", cats=[])
        if g is not None:
            u, v, how = g
            near2 = [b for b in v2 if np.hypot(b[0] - u, b[1] - v) < TOL]
            if near2:
                b = min(near2, key=lambda b: np.hypot(b[0] - u, b[1] - v))
                u, v, how = b[0], b[1], how + "+v2"
            x["ball"], x["how"] = (u, v), how
            hit = lambda bl: any(np.hypot(b[0] - u, b[1] - v) < TOL for b in bl)  # noqa: E731
            x["hit1"], x["hit2"] = hit(v1), hit(v2)
            x["far1"] = sum(np.hypot(b[0] - u, b[1] - v) > FAR for b in v1)
            x["far2"] = sum(np.hypot(b[0] - u, b[1] - v) > FAR for b in v2)
            if sp is not None and np.hypot(sp[0] - u, sp[1] - v) <= D.SPOT_R:
                x["cats"].append("laser")
            yy, xx = int(round(v)), int(round(u))
            y0, y1, x0, x1 = max(0, yy - 15), min(400, yy + 16), max(0, xx - 15), min(640, xx + 16)
            if b1.near[y0:y1, x0:x1].any():
                x["cats"].append("disc")
            if not x["hit1"]:
                x["cats"].append("lost")
        else:
            x["n1"], x["n2"] = len(v1), len(v2)
            x["cats"].append("noball")
        if any(b[4] == 3 for b in v2):
            x["cats"].append("streak")
        if any(b[2] > 3000 for b in r["blobs"]):
            x["cats"].append("hand")
        out.append(x)
    return d, out


def table(results):
    cats = ["laser", "disc", "lost", "streak", "hand"]
    for d, res in results:
        ball = [x for x in res if x["ball"] is not None]
        nob = [x for x in res if x["ball"] is None]
        print(f"{d}: {len(res)} frames, ball in {len(ball)}")
        print(f"   all ball frames   v1 {sum(x['hit1'] for x in ball):5d}  v2 {sum(x['hit2'] for x in ball):5d}  / {len(ball)}")
        for c in cats:
            v = [x for x in ball if c in x["cats"]]
            if v:
                print(f"   {c:16s}  v1 {sum(x['hit1'] for x in v):5d}  v2 {sum(x['hit2'] for x in v):5d}  / {len(v)}")
        if ball:
            print(f"   blobs > {FAR} px from the ball per frame   v1 {np.mean([x['far1'] for x in ball]):.2f}  "
                  f"v2 {np.mean([x['far2'] for x in ball]):.2f}")
        if nob:
            print(f"   blobs per frame without ball ({len(nob)})  v1 {np.mean([x['n1'] for x in nob]):.2f}  "
                  f"v2 {np.mean([x['n2'] for x in nob]):.2f}")
        st = [x["row"]["seq"] for x in res if "streak" in x["cats"]]
        if st:
            print(f"   streak pass fired in {len(st)} frames: {st}")


def extract(out_dir, results):
    os.makedirs(out_dir, exist_ok=True)
    fields = ["file", "source", "seq", "categories", "ball_u", "ball_v", "ball_ref", "laser_u", "laser_v",
              "spot_status", "v1_hit", "v2_hit", "v1_blobs", "v2_blobs"]
    n = 0
    with open(os.path.join(out_dir, "labels.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fields)
        w.writeheader()
        for d, res in results:
            src = os.path.basename(os.path.dirname(d)) + "/" + os.path.basename(d)
            sub = os.path.join(out_dir, src.replace("/", "__"))
            os.makedirs(sub, exist_ok=True)
            keep = [x for x in res if set(x["cats"]) - {"noball"} or ("noball" in x["cats"] and x["row"]["seq"] % 5 == 0)]
            for bgf in sorted({x["row"]["bg"] for x in keep}):
                shutil.copy2(os.path.join(d, bgf), sub)
            for x in keep:
                r = x["row"]
                shutil.copy2(os.path.join(d, r["file"]), sub)
                fmt = lambda bl: " ".join(f"{b[0]:.1f},{b[1]:.1f},{b[2]},p{b[4]}" for b in bl)  # noqa: E731
                w.writerow(dict(file=os.path.basename(sub) + "/" + r["file"], source=src, seq=r["seq"],
                                categories=";".join(x["cats"]),
                                ball_u=f"{x['ball'][0]:.1f}" if x["ball"] else "", ball_v=f"{x['ball'][1]:.1f}" if x["ball"] else "",
                                ball_ref=x["how"], laser_u=f"{x['spot'][0]:.1f}" if x["spot"] else "",
                                laser_v=f"{x['spot'][1]:.1f}" if x["spot"] else "", spot_status=r["sst"],
                                v1_hit=int(x.get("hit1", 0)), v2_hit=int(x.get("hit2", 0)), v1_blobs=fmt(x["v1"]),
                                v2_blobs=fmt(x["v2"])))
                n += 1
    print(f"{n} frames to {out_dir} (labels.csv; backgrounds next to their frames)")


if __name__ == "__main__":
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd == "extract":
        out_dir, dirs = args[0], args[1:]
    else:
        dirs = args
    with ProcessPoolExecutor() as ex:
        results = list(ex.map(analyse, dirs))
    table(results)
    if cmd == "extract":
        extract(out_dir, results)
