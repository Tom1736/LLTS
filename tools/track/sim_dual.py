#!/usr/bin/env python3
"""Offline test of dual_core.Fusion in the deployed layout: camera A (acam.c on the Pi 4B, the
calibration's camera B: 1280x800, fast band frames at 1 ms exposure, ~805 fps; after 2 misses in a
row, or for acquisition, whole frames at 100 fps and ~9.75 ms exposure until it finds the object
again) gives the clock; camera B (fastcam.c on the Pi 3B, the calibration's camera A: 640x400 bands,
400 fps, 1 ms) sends its lines over the UART and is mapped through the reference pulse. Both
cameras' timing, line delays, missed detections, distractor blobs and an occlusion (the ball
disappears, so the system must lose it, acquire it in camera A's slow mode and confirm it in camera
B). Prints the aim error at the moment the galvo command would show, aiming as follow3d_dual.py does
(every --aim-us on whatever frame comes; t_aim = now + DAC write + D + hold x aim period), and the
fusion's CPU time per camera line on this machine.

usage: sim_dual.py [--seconds 6] [--seed 1] [--calib calib/galvo-2026-12-14-fast] [--a-offset-err-us 0]
                   [--a-fast-us 1251] [--a-miss 0.05] [--a-noise 0.7] [--b-noise 0.3]
"""
import argparse
import heapq
import math
import os
import random
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dual_core as dc  # noqa: E402

LINE_US = 1530 / 192.0
EXPO_B, B_PERIOD = 1000.0, 2500.0
EXPO_A_FAST = 126 * LINE_US                 # 1 ms
EXPO_A_SLOW = 1224 * LINE_US                # 9.75 ms: the most 100 fps allows (VTS 1254 - 30)
A_SLOW = (1254 + 0.95) * LINE_US            # 10.0 ms
A_SLOW_LAT, A_FAST_LAT = 3000.0, 500.0      # camera A (local) line arrives this long after the frame timestamp
B_LAT = 2000.0                              # camera B (Pi 3B): processing + the UART
PI_OFFSET = 0.0                             # the Pi 3B's frames on the Pi 4B's clock (dual_core.ClockMap)


def ball(t_us):
    t = t_us / 1e6
    return np.array([350 * math.sin(2 * math.pi * 0.6 * t), 250 * math.cos(2 * math.pi * 0.9 * t) - 100,
                     1900 + 500 * math.sin(2 * math.pi * 0.25 * t)])


def line(seq, ts, cands, locked, edge, since, expo, cmode=0, tr=8.0, h=400, miss=0, trk=1, tu=-1.0, tv=-1.0):
    """A frame line in acam/fastcam layout."""
    s = f"{seq} {int(ts)} -1 -1 0 0 -1 -1 1 500 {locked} {edge} 0 0.0 {len(cands)}"
    for u, v in cands:
        s += f" {u:.2f} {v:.2f} 300"
    s += f" 0 {h} 1.0 {trk} {tu:.2f} {tv:.2f} {tr} 0 {miss} {since:.0f} 0 0 0 0 0 {cmode} 0 {expo:.0f}"
    return s


class CamA:
    """acam.c's mode logic: 'acq' (slow, whole frames, reports blobs), 'slow' (re-search after
    misses, whole frames from the prediction), 'fast' (band, own target)."""

    def __init__(self, rnd, fast_us, p_miss, noise, switch_after=2, lost_runs=5):
        self.rnd, self.fast_us, self.p_miss, self.noise = rnd, fast_us, p_miss, noise
        self.mode, self.miss, self.switch_after, self.lost_runs = "acq", 0, switch_after, lost_runs
        self.pred_until = -1e18
        self.frames = {"fast": 0, "slow": 0, "acq": 0}

    def period(self):
        return self.fast_us if self.mode == "fast" else A_SLOW

    def expo(self):
        return EXPO_A_FAST if self.mode == "fast" else EXPO_A_SLOW

    def command(self, msg, now):
        w = msg.split()[0]
        if w == "acq":
            self.mode, self.miss = "acq", 0
        elif w == "pred":
            self.pred_until = now + 15000
            if self.mode == "acq":
                self.mode, self.miss = "slow", 0

    def frame(self, seen, uv, now):
        """One frame: (cands, cmode, h, miss, trk) for the line; then the mode for the next frame."""
        mode = self.mode
        self.frames[mode] += 1
        found = seen and self.rnd.random() > self.p_miss
        c = [(uv[0] + self.rnd.gauss(0, self.noise), uv[1] + self.rnd.gauss(0, self.noise))] if found else []
        if mode == "acq":
            if self.rnd.random() < 0.5:
                c.insert(0, (self.rnd.uniform(0, 1280), self.rnd.uniform(0, 800)))   # a darker distractor first
            return c, 1, 800, 0, 0
        if mode == "slow":
            if found:
                self.mode, self.miss = "fast", 0
            else:
                self.miss += 1
                if self.miss >= self.switch_after + self.lost_runs:
                    self.mode, self.miss = "acq", 0
            return c, 4, 800, self.miss, 1 if found else 2
        if found:
            self.miss = 0
        else:
            self.miss += 1
            if self.miss >= self.switch_after:
                self.mode = "slow"
        return c, 0, 96, self.miss, 1 if found else 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--calib", default="calib/galvo-2026-12-14-fast")
    ap.add_argument("--a-offset-err-us", type=float, default=0.0, help="error in the A clock offset the fusion assumes")
    ap.add_argument("--aim-us", type=float, default=2500, help="aim at most this often (follow3d_dual --aim-us)")
    ap.add_argument("--hold", type=float, default=0.5, help="aim this many aim periods after the command shows")
    ap.add_argument("--a-fast-us", type=float, default=(156 + 0.95) * LINE_US, help="camera A's fast frame period")
    ap.add_argument("--a-miss", type=float, default=0.05, help="camera A: chance to miss a visible ball per frame")
    ap.add_argument("--a-noise", type=float, default=0.7, help="camera A blob noise, 1280x800 px")
    ap.add_argument("--b-noise", type=float, default=0.3, help="camera B blob noise, 640x400 px")
    ap.add_argument("--quiet", action="store_true", help="only the summary lines")
    a = ap.parse_args()
    rnd = random.Random(a.seed)
    S = dc.stereo.Stereo.from_json(os.path.join(HERE, "..", "..", a.calib, "stereo.json"))
    F = dc.Fusion(S, remote_offset_us=PI_OFFSET + a.a_offset_err_us)
    A = CamA(rnd, a.a_fast_us, a.a_miss, a.a_noise)
    t0, end = 1e6, 1e6 + a.seconds * 1e6
    occluded = lambda t: t0 + 2.5e6 <= t < t0 + 2.9e6  # noqa: E731
    edge_rt_off = 1_700_000_000_000_000                # realtime - monotonic, us (both Pis, NTP within 3 ms)

    ev = []                                            # (time, order, kind, payload)
    order = 0

    def push(t, kind, payload):
        nonlocal order
        order += 1
        heapq.heappush(ev, (t, order, kind, payload))

    k = 0
    while t0 + k * B_PERIOD < end:                     # camera B frames: arrive B_LAT after the timestamp
        push(t0 + k * B_PERIOD + B_LAT, "B", (t0 + k * B_PERIOD, k))
        k += 1
    push(t0 + 777, "Aframe", 0)                        # camera A: free-running, its own phase
    state_b = "idle"
    errs, ready, modes, events, t_lost, last_aim = [], 0, {}, [], None, -1e18
    cpu = {"A": [0.0, 0], "B": [0.0, 0]}
    while ev:
        tnow, _, kind, payload = heapq.heappop(ev)
        if tnow >= end + 20000:
            break
        if kind == "Aframe":                           # camera A exposes and searches a frame now
            ts, seq = tnow, payload
            if ts < end:
                expo = A.expo()
                tc = ts - dc.expo_shift(expo)          # its time in the fusion's convention (dual_core.expo_shift, measured)
                vis = not occluded(tc)
                Pm = np.mean([ball(tc + dt) for dt in np.linspace(-expo / 2, expo / 2, 11)], 0)
                (u, v), _ = F.project(Pm)
                c, cmode, h, miss, trk = A.frame(vis, (u, v), tnow)
                edge = math.floor(ts / 100000) * 100000
                lat = A_FAST_LAT if cmode == 0 else A_SLOW_LAT
                ln = line(seq, ts, c, 1, edge + edge_rt_off, ts - edge, expo, cmode=cmode, tr=15.0,
                          h=h, miss=miss, trk=trk, tu=u, tv=v)
                push(ts + lat, "A", ln)
                push(ts + A.period(), "Aframe", seq + 1)
            continue
        if kind == "B":
            ts, seq = payload
            arrive = tnow
            vis = not occluded(ts)
            c = []
            if state_b != "idle" and vis and rnd.random() > 0.1:
                _, (u, v) = F.project(ball(ts))
                c.append((u + rnd.gauss(0, a.b_noise), v + rnd.gauss(0, a.b_noise)))
            if state_b != "idle" and rnd.random() < 0.3:
                c.insert(0, (rnd.uniform(0, 640), rnd.uniform(0, 400)))
            edge = math.floor(ts / 100000) * 100000
            # the Pi 3B: its own clock and edge realtimes; since_us such that the mapping gives ts
            fr = dc.parse_dual(line(seq, ts + 123456, c, 1, edge + edge_rt_off + 2000, ts - edge - PI_OFFSET, EXPO_B))
            c0 = time.perf_counter()
            out = F.on_b(fr, arrive)
            cpu["B"][0] += time.perf_counter() - c0
            cpu["B"][1] += 1
            modes[F.mode] = modes.get(F.mode, 0) + 1
        else:                                          # a camera A line arrives
            arrive = tnow
            fr = dc.parse_dual(payload)
            c0 = time.perf_counter()
            out = F.on_a(fr, arrive)
            cpu["A"][0] += time.perf_counter() - c0
            cpu["A"][1] += 1
        # aim as follow3d_dual.py: on whatever frame comes, at most every --aim-us
        if F.mode == "track" and arrive - last_aim >= a.aim_us:
            last_aim = arrive
            ready += F.ready()
            lead = 850 + 300 + a.hold * a.aim_us             # D + DAC write + hold x aim period
            P = F.aim_point(arrive + lead)
            if P is not None and not occluded(arrive):
                T = ball(arrive + lead)
                d, r = P - T, T / np.linalg.norm(T)          # along / across the Pi 3B camera's view ray
                xh = np.array([1.0, 0, 0])
                hdir = xh - (xh @ r) * r
                hdir /= np.linalg.norm(hdir)
                errs.append((np.linalg.norm(d), np.linalg.norm(d - (d @ r) * r), abs(d @ r), abs(d @ hdir),
                             abs(d @ np.cross(r, hdir))))
        for cam_, msg in out:
            w = msg.split()[0]
            if cam_ == "A":
                A.command(msg, arrive + 1000)
            elif w in ("acq", "idle"):
                state_b = w
            elif w in ("pred", "track", "line", "hint"):
                state_b = "track"
        if F.row.get("event"):
            events.append(f"{arrive / 1e6 - 1:7.3f} s  {F.row['event']}")
            if F.row["event"].startswith("lost"):
                t_lost = arrive
            if F.row["event"].startswith("confirmed") and t_lost is not None and arrive > 2.9e6 + t0:
                events.append(f"          back {(arrive - 2.9e6 - t0) / 1e3:.0f} ms after the ball reappeared")
                t_lost = None
            F.row["event"] = None
    if not a.quiet:
        for e in events:
            print(e)
    e = np.array(errs)
    print(f"modes (B frames): {modes}; aimed in {ready} frames; camera A frames {A.frames}; stats {F.stats}")
    for i, name in enumerate(("3D", "across Pi 3B cam's ray", "  horizontal", "  vertical", "along it (depth)")):
        j = (0, 1, 3, 4, 2)[i]
        print(f"aim error {name:22s}: median {np.median(e[:, j]):6.2f} mm, p95 {np.percentile(e[:, j], 95):6.2f} mm, "
              f"max {e[:, j].max():6.1f} mm ({len(e)} frames)")
    sim_s = a.seconds
    print("fusion CPU on this machine: " + ", ".join(
        f"camera {c} {1e3 * v[0] / max(v[1], 1):.3f} ms per line ({v[1] / sim_s:.0f} lines/s)" for c, v in cpu.items())
        + f"; {sum(v[0] for v in cpu.values()) / sim_s * 100:.0f}% of one core")


if __name__ == "__main__":
    main()
