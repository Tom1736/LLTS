#!/usr/bin/env python3
"""Offline test of dual_core.Fusion: a simulated ball seen by camera A (50 fps, 10 ms exposure,
1280x800) and camera B (400 fps, 640x400), with both cameras' timing, line delays, missed
detections, distractor blobs and an occlusion (the ball disappears, so the system must lose it,
acquire it in camera A and confirm it in camera B). Prints the aim error at the moment the galvo
command would show, as follow3d_dual.py aims (t_aim = now + DAC write + D + hold x frame period).

usage: sim_dual.py [--seconds 6] [--seed 1] [--calib calib/galvo-2026-11-30-fast] [--a-offset-err-us 0]
"""
import argparse
import math
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dual_core as dc  # noqa: E402

EXPO_A, EXPO_B = 10000.0, 1000.0
A_PERIOD, B_PERIOD = 20000.0, 2500.0


def ball(t_us):
    t = t_us / 1e6
    return np.array([350 * math.sin(2 * math.pi * 0.6 * t), 250 * math.cos(2 * math.pi * 0.9 * t) - 100,
                     1900 + 500 * math.sin(2 * math.pi * 0.25 * t)])


def line(seq, ts, cands, locked, edge, since, expo, cmode=0, tr=8.0):
    """A frame line in slowcam/fastcam layout."""
    s = f"{seq} {int(ts)} -1 -1 0 0 -1 -1 1 500 {locked} {edge} 0 0.0 {len(cands)}"
    for u, v in cands:
        s += f" {u:.2f} {v:.2f} 300"
    s += f" 0 400 1.0 1 -1 -1 {tr} 0 0 {since:.0f} 0 0 0 0 0 {cmode} 0 {expo:.0f}"
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--calib", default="calib/galvo-2026-11-30-fast")
    ap.add_argument("--a-offset-err-us", type=float, default=0.0, help="error in the A clock offset the fusion assumes")
    ap.add_argument("--lead-us", type=float, default=850 + 300 + 1250, help="D + DAC write + hold")
    a = ap.parse_args()
    rnd = random.Random(a.seed)
    S = dc.stereo.Stereo.from_json(os.path.join(HERE, "..", "..", a.calib, "stereo.json"))
    F = dc.Fusion(S, a_offset_us=-160.0 + a.a_offset_err_us)
    t0, end = 1e6, 1e6 + a.seconds * 1e6
    occluded = lambda t: t0 + 2.5e6 <= t < t0 + 2.9e6  # noqa: E731
    edge_rt_off = 1_700_000_000_000_000                # realtime - monotonic, us (both Pis, NTP within 3 ms)

    def proj(P):
        (uA, vA), (uB, vB) = F.project(P)
        return uA, vA, uB, vB

    ev = []
    k = 0
    while t0 + k * B_PERIOD < end:                     # camera B frames: (arrival, kind, ts)
        ts = t0 + k * B_PERIOD
        ev.append((ts + 1200, "B", ts, k))
        k += 1
    j = 0
    while t0 + 3000 + j * A_PERIOD < end:              # camera A frames: timestamp phase 3 ms after B's
        ts = t0 + 3000 + j * A_PERIOD                  # A's frame timestamp in B's convention
        ev.append((ts + 2800, "A", ts, j))
        j += 1
    ev.sort()
    state = {"A": "acq", "B": "idle"}
    errs, ready, modes, events, t_lost = [], 0, {}, [], None
    for arrive, cam, ts, seq in ev:
        edge = math.floor(ts / 100000) * 100000
        since = ts - edge
        vis = not occluded(ts)
        if cam == "B":
            c = []
            if state["B"] != "idle" and vis and rnd.random() > 0.1:
                _, _, u, v = proj(ball(ts))
                c.append((u + rnd.gauss(0, 0.3), v + rnd.gauss(0, 0.3)))
            if state["B"] != "idle" and rnd.random() < 0.3:
                c.insert(0, (rnd.uniform(0, 640), rnd.uniform(0, 400)))
            fr = dc.parse_dual(line(seq, ts, c, 1, edge + edge_rt_off, since, EXPO_B))
            out = F.on_b(fr, arrive)
            if F.mode == "track":
                ready += F.ready()
                P = F.aim_point(arrive + a.lead_us)
                if P is not None and vis:
                    T = ball(arrive + a.lead_us)
                    d, r = P - T, T / np.linalg.norm(T)       # along / across camera A's view ray
                    errs.append((np.linalg.norm(d), np.linalg.norm(d - (d @ r) * r), abs(d @ r)))
            modes[F.mode] = modes.get(F.mode, 0) + 1
        else:
            # exposure [ts - 10 ms, ts] in B's convention, minus the Pis' 160 us; centroid = mean position
            tc = ts - 160 - (EXPO_A - EXPO_B) / 2         # dual_core.ClockMap's model
            c = []
            if vis and rnd.random() > 0.05:
                Pm = np.mean([ball(tc + dt) for dt in np.linspace(-EXPO_A / 2, EXPO_A / 2, 11)], 0)
                u, v, _, _ = proj(Pm)
                c.append((u + rnd.gauss(0, 0.7), v + rnd.gauss(0, 0.7)))
            if state["A"] == "acq" and rnd.random() < 0.5:
                c.insert(0, (rnd.uniform(0, 1280), rnd.uniform(0, 800)))   # a darker distractor first
            since_a = since                            # camera A's frame starts at the same label as ts
            fr = dc.parse_dual(line(seq, ts + 123456, c, 1, edge + edge_rt_off + 2000, since_a, EXPO_A,
                                    cmode=1 if state["A"] == "acq" else 0, tr=15.0))
            out = F.on_a(fr, arrive)
        for cam_, msg in out:
            w = msg.split()[0]
            if w in ("acq", "idle"):
                state[cam_] = w
            elif w in ("pred", "track", "line", "hint"):
                state[cam_] = "track"
        if F.row.get("event"):
            events.append(f"{arrive / 1e6 - 1:7.3f} s  {F.row['event']}")
            if F.row["event"].startswith("lost"):
                t_lost = arrive
            if F.row["event"].startswith("confirmed") and t_lost is not None and arrive > 2.9e6 + t0:
                events.append(f"          back {(arrive - 2.9e6 - t0) / 1e3:.0f} ms after the ball reappeared")
                t_lost = None
            F.row["event"] = None
    for e in events:
        print(e)
    e = np.array(errs)
    print(f"modes (B frames): {modes}; aimed in {ready} frames; stats {F.stats}")
    for i, name in enumerate(("3D", "across camera A's ray", "along it (depth)")):
        print(f"aim error {name:22s}: median {np.median(e[:, i]):6.2f} mm, p95 {np.percentile(e[:, i], 95):6.2f} mm, "
              f"max {e[:, i].max():6.1f} mm ({len(e)} frames)")


if __name__ == "__main__":
    main()
