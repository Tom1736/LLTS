#!/usr/bin/env python3
"""Replay a follow3d_dual.py run's frame lines through the fusion (dual_core.Fusion) offline, to
compare calibrations and fusion settings on the same recording. Runs on the PC.

  replay_dual.py RUN [--calib DIR ...] [--gate 16] [--lost-runs 20] [--a-lost-ms 60] [--a-px 1.5] [--b-px 1.0]
                 [--score] [--timing] [--coverage] [--fast-aim] [--q 1e9] [--init-sv 3000] [--init-sa 3e4] [--reanchor-sv 1500]

RUN: the run's log without extension (~/runs/follow3d_dual_<time>: its .csv and _lines.txt).
Frames in a poll are fused in exposure order. A poll is reconstructed from the CSV's
t_meas_us + lag_us (frames the tracker couldn't time get the previous one's). Limits: the cameras
did what the recorded run's commands told them (bands, searches), not what this fusion would have
sent, so a setting that changes the commands is judged only on frames the run happened to record.
Prints: time in TRACK, track lengths and why they ended, measurements used / gated per camera.
"""
import argparse
import collections
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
import dual_core as dc  # noqa: E402
import galvo  # noqa: E402
import jump_guard  # noqa: E402
import stereo  # noqa: E402


def batches(run):
    """Group frames by read time. CSV truncation can cost one microsecond."""
    rows = {}
    with open(run + ".csv") as log:
        for row in csv.DictReader(log):
            rows[row["cam"], int(row["seq"])] = row
    now, batch = None, []
    with open(run + "_lines.txt") as lines:
        for ln in lines:
            cam, _, raw = ln.partition("\t")
            fr = dc.parse_dual(raw)
            if fr is None:
                continue
            r = rows.get((cam, fr["seq"]), {})
            arrival = int(r["t_meas_us"]) + int(r["lag_us"]) if r.get("t_meas_us") and r.get("lag_us") else now
            if arrival is None:
                continue
            if now is None or abs(arrival - now) > 1:
                if batch:
                    yield now, batch
                now, batch = arrival, []
            fr["log"] = r
            batch.append((cam, fr))
    if batch:
        yield now, batch


class Coverage:
    """Score periodic holds against stereo detections, including missed starts.
    The sample set is independent of replay's accepted frames. This models
    nominal beam geometry and clipping, not actual laser hits."""
    def __init__(self, S, cal):
        from follow3d_crop import FastAim
        self.model = dc.Fusion(S)
        self.cal, self.aim = cal, FastAim(cal.g)
        self.obs = {"A": [], "B": []}
        self.rays = []

    def observe(self, cam, t, fr):
        if not fr["cands"]:
            return
        # Prefer unambiguous frames. With competing blobs require a
        # nearby target from the camera's own tracker.
        def distance(p):
            return np.hypot(p[0] - fr["tu"], p[1] - fr["tv"])
        blob = min(fr["cands"], key=distance)
        if len(fr["cands"]) > 1 and (fr["trk"] != 1 or fr["miss"] or distance(blob) > max(8., 2 * fr["tr"])):
            return
        self.obs[cam].append((t, *blob))

    def codes(self, p):
        return self.cal.codes(*self.aim.angles_for(p))

    def command(self, t, point):
        volts = np.clip(self.codes(point), 0., 10.)
        if np.isfinite(volts).all():
            origin, direction = self.cal.beam(*volts)
            self.rays.append((t, *origin, *direction))

    def samples(self):
        # Interpolate short B brackets at A's exposure. Exclude very
        # different rays, implausible sizes and unreachable ball centres.
        f = self.model
        b = np.asarray(sorted(self.obs["B"]))
        if len(b) < 2:
            return
        for t, u, v, area in sorted(self.obs["A"]):
            j = b[:, 0].searchsorted(t)
            if j == 0 or j == len(b):
                continue
            left, right = b[j - 1], b[j]
            dt = right[0] - left[0]
            if not 0 < dt <= 7500:
                continue
            _, x, y, other = left + (right - left) * ((t - left[0]) / dt)
            p, gap = f.triangulate(f.zA(u, v), f.zB(x, y))
            z = p[2]
            if not (f.depth[0] < z < f.depth[1] and gap < .005 * z):
                continue
            da = 2 * np.sqrt(area / np.pi) * z / f.KA_[1, 1]
            db = 4 * np.sqrt(other / np.pi) * z / f.KB_[1, 1]
            if 15 <= da <= 75 and 20 <= db <= 65 and all(0. <= volts <= 10. for volts in self.codes(p)):
                yield t, *p

    def errors(self):
        """One distance per reachable sample. Missing or stale holds count as misses."""
        samples = np.asarray(list(self.samples()))
        if not len(samples) or not self.rays:
            return np.full(len(samples), np.inf)
        rays = np.asarray(self.rays)
        t = samples[:, 0]
        j = rays[:, 0].searchsorted(t, side="right") - 1
        fresh = (j >= 0) & (t - rays[j, 0] <= 10000)
        delta = samples[:, 1:] - rays[j, 1:4]
        miss = np.linalg.norm(np.cross(delta, rays[j, 4:]), axis=1)
        return np.where(fresh, miss, np.inf)

    def report(self):
        miss = self.errors()
        if not len(miss):
            print("   no reachable stereo samples")
            return
        held, hits = np.isfinite(miss).sum(), (miss < 20).sum()
        print(f"   periodic coverage: {held} recent predictions, nominal beam within 20 mm at "
              f"{hits}/{len(miss)} reachable stereo samples ({100 * hits / len(miss):.1f}%)")


class TimingScore:
    """Isolate command timing with the same fusion and the same camera lines.
    Compare the point held at each later A detection, excluding long gaps.
    Model a step at the mirror midpoint and no clipping or jump limiting.
    The first fast stereo match can trigger a command partway through a poll."""
    def __init__(self, period, delay_us, work_us=dc.AIM_WORK_US, coverage=None, hold=.5, fixed_hold=False):
        self.coverage = coverage
        self.period, self.delay, self.work = period, delay_us, work_us
        self.due = [-np.inf, -np.inf]
        self.busy = [-np.inf, -np.inf]
        self.commands = [[], []]
        self.cadence = dc.AimCadence(period, not fixed_hold)
        self.hold = hold
        self.timed = 0

    def _command(self, F, t, i, period):
        effective = t + self.work + self.delay
        # Keep the historical frame-only comparison fixed. The periodic loop
        # estimates how long this command will last just like the live loop.
        hold_us = self.hold * self.cadence.interval if i == 1 else period / 2
        point = F.aim_point(effective + hold_us)
        if point is None:
            self.due[i] = -np.inf
            if i == 1:
                self.cadence.reset()
            return False
        self.commands[i].append((effective, *F.project(point)[0]))
        if i == 1:
            self.cadence.written(t + self.work)
            if self.coverage:
                self.coverage.command(effective, point)
        self.due[i] = t + period
        self.busy[i] = t + self.work
        return True

    def before_read(self, F, now):
        while np.isfinite(self.due[1]) and max(self.busy[1], self.due[1]) < now:
            if not self._command(F, max(self.busy[1], self.due[1]), 1, self.period):
                break
            self.timed += 1

    def poll(self, F, now, batch_us):
        for i, period in enumerate((2500., self.period)):
            t = max(now, self.busy[i]) + batch_us
            self.busy[i] = t
            if not F.ready():
                self.due[i] = -np.inf
                if i == 1:
                    self.cadence.reset()
            elif t >= self.due[i]:
                self._command(F, t, i, period)

    def report(self, observed):
        if self.coverage:
            self.coverage.report()
        if not observed or not all(self.commands):
            return
        samples = np.asarray(observed)
        times, xy = samples[:, 0], samples[:, 1:]
        valid = np.ones(len(times), bool)
        err = []
        for commands in self.commands:
            cmd = np.asarray(commands)
            j = np.searchsorted(cmd[:, 0], times, side="right") - 1
            valid &= (j >= 0) & (times - cmd[j, 0] <= 10000)
            err.append(np.linalg.norm(xy - cmd[j, 1:], axis=1))
        print(f"   timing: {len(self.commands[0])} frame-only predictions, "
              f"{len(self.commands[1])} periodic ({self.timed} between polls)")
        if valid.any():
            med, p95 = np.percentile(np.column_stack(err)[valid], [50, 95], axis=0)
            print(f"   held projection at {valid.sum()} A detections, frame-only / periodic "
                  f"median {med.round(2)} px, p95 {p95.round(2)} px")


class AimScore:
    """Compare on the same polls, using acam's own detections as a proxy.
    The recorded aim time is the newest fused timestamp plus logged lead.
    Replay uses poll time + estimated batch processing + 3 ms for the
    command, mirror response and hold. Camera commands stay as recorded."""
    def __init__(self, frame_us=450, cal=None, timing=None):
        self.timing = timing
        self.cal = cal
        if cal is not None:
            from follow3d_crop import FastAim
            self.aim = FastAim(cal.g)
            self.guard = jump_guard.JumpGuard()
            self.angles, self.side, self.codes = (0., 0.), (0., 0.), (5., 5.)
        self.frame_us = frame_us
        self.observed, self.pairs = [], []
        self.logged = self.replayed = 0
        self.latest = None
        self.last_aim = -float("inf")

    def observe(self, batch):
        self.batch_us = self.frame_us * len(batch)
        self.timed_us = 0
        self.original = None
        for cam, fr in batch:
            r = fr["log"]
            if not r.get("t_meas_us"):
                continue
            t = int(r["t_meas_us"])
            if self.timing and self.timing.coverage:
                self.timing.coverage.observe(cam, t, fr)
            if r["mode"] != dc.TRACK:
                self.latest = None
            elif int(r["used"]):
                self.latest = max(t, self.latest or t)
            if cam == "A" and fr["trk"] == 1 and not fr["miss"] and fr["cands"]:
                u, v, _ = min(fr["cands"], key=lambda c: (c[0] - fr["tu"]) ** 2 + (c[1] - fr["tv"]) ** 2)
                self.observed.append((t, u, v))
            if self.latest is not None and r.get("lead_ms") and np.isfinite(float(r["lead_ms"])):
                lead = 1000 * float(r["lead_ms"])
                self.original = self.latest + lead, lead, [float(r["aim" + k]) for k in "XYZ"]
                self.old_codes = float(r["dac_x"]), float(r["dac_y"])
                self.logged += 1

    def fast_start(self, F, now, index):
        # Tick immediately, then charge only the remaining frames at the end
        # of the poll. Keep the complete batch time for the frame-only score.
        elapsed = index * self.frame_us
        self.timing.poll(F, now, elapsed - self.timed_us)
        self.timed_us = elapsed

    def sample(self, F, now):
        if self.timing:
            self.timing.poll(F, now, self.batch_us - self.timed_us)
        now += self.batch_us
        if now - self.last_aim < 2500 or not F.ready():
            return
        self.last_aim = now
        t = now + 3000
        p = F.aim_point(t)
        if p is None:
            return
        self.replayed += 1
        if self.cal is not None:
            angles = self.aim.angles_for(p, self.angles)
            if np.isfinite(angles).all():
                target, side = dc.tracking_codes(self.cal, angles, self.codes, self.side)
                cmd = self.guard(*np.clip(target, 0., 10.), *self.codes, now)
                if max(abs(cmd[c] - self.codes[c]) for c in (0, 1)) > .002:
                    self.codes, self.side = cmd, side
                self.angles = angles
        if self.original:
            t0, lead, old = self.original
            codes = (*self.old_codes, *self.codes) if self.cal is not None else ()
            self.pairs.append((t0, t, lead, t - F.ekf.t, *F.project(np.asarray(old))[0], *F.project(p)[0], *codes))

    def report(self):
        if self.timing:
            self.timing.report(self.observed)
        print(f"   logged frame moves {self.logged}, frame-only replay predictions {self.replayed}, matched polls {len(self.pairs)}")
        if not self.pairs or len(self.observed) < 2:
            return
        pairs = np.asarray(self.pairs)
        ts, u, v = np.asarray(sorted(self.observed)).T

        def pixel(t):
            return np.column_stack([np.interp(t, ts, c) for c in (u, v)])

        def bracketed(t):
            i = np.searchsorted(ts, t).clip(1, len(ts) - 1)
            return (ts[i] - ts[i - 1] <= 6500) & (t >= ts[0]) & (t <= ts[-1])

        t0, t = pairs[:, 0], pairs[:, 1]
        valid = bracketed(t0) & bracketed(t)
        slow = valid & bracketed(t - 20000) & bracketed(t + 20000)
        slow &= np.linalg.norm(pixel(t + 20000) - pixel(t - 20000), axis=1) < 20
        errors = np.column_stack([np.linalg.norm(pairs[:, 4:6] - pixel(t0), axis=1),
                                  np.linalg.norm(pairs[:, 6:8] - pixel(t), axis=1)])
        print("   median lead (ms), logged / replay", np.round(np.median(pairs[:, 2:4], axis=0) / 1000, 2))
        for label, mask in [("all", valid), ("slow", slow)]:
            if mask.any():
                med, p95 = np.percentile(errors[mask], [50, 95], axis=0)
                print(f"   {label} ({mask.sum()}) acam difference in px, logged / replay, "
                      f"median {med.round(2)}, p95 {p95.round(2)}")

        self.jitter(t0, t, pairs[:, 4:8], slow, "px")
        if self.cal is not None:
            self.jitter(t0, t, 1000 * pairs[:, 8:12], slow, "mV")

    @staticmethod
    def jitter(t0, t, values, slow, units):
        # Deviation from a straight path between adjacent slow-motion
        # predictions. Use each run's command times, since spacing varies.
        keep = slow[1:-1] & slow[:-2] & slow[2:]
        deviations = []
        for times, uv in [(t0, values[:, :2]), (t, values[:, 2:])]:
            dt = np.diff(times)
            near = (dt > 0) & (dt <= 40000)
            keep &= near[:-1] & near[1:]
            f = dt[:-1] / np.maximum(dt[:-1] + dt[1:], 1)
            expected = uv[:-2] + f[:, None] * (uv[2:] - uv[:-2])
            deviations.append(np.linalg.norm(uv[1:-1] - expected, axis=1))
        if keep.any():
            med, p95 = np.percentile(np.column_stack(deviations)[keep], [50, 95], axis=0)
            print(f"   slow jitter ({keep.sum()}) in {units}, logged / replay, median {med.round(2)}, p95 {p95.round(2)}")


def replay(run, S, score=None, **kw):
    F = dc.Fusion(S, acam_cal="B", local="A", **kw)
    segs, cur, why = [], None, collections.Counter()
    per = {c: collections.Counter() for c in "AB"}
    for now, batch in batches(run):
        if score:
            if getattr(score, "timing", None):
                score.timing.before_read(F, now)
            score.observe(batch)
        for index, (cam, fr) in enumerate(dc.order_batch(batch, F.clock), 1):
            mode0 = F.mode
            (F.on_b if cam == "B" else F.on_a)(fr, now)
            row = F.row
            if row.get("fast_start") and index < len(batch) and getattr(score, "timing", None):
                score.fast_start(F, now, index)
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
        if score:
            score.sample(F, now)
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
    ap.add_argument("--score", action="store_true", help="compare logged moves and replay predictions against later acam blobs")
    ap.add_argument("--timing", action="store_true", help="compare frame-only and periodic holds on the same fusion")
    ap.add_argument("--coverage", action="store_true", help="include --timing and model periodic beam coverage at 0–10 V")
    ap.add_argument("--aim-us", type=float, default=dc.AIM_US, help="--timing: nominal period in us")
    ap.add_argument("--work-us", type=float, default=dc.AIM_WORK_US, help="--timing: estimated solve and write time in us")
    ap.add_argument("--hold", type=float, default=.5, help="--timing: fraction of the write interval to lead")
    ap.add_argument("--fixed-hold", action="store_true", help="--timing: use the nominal period for lead")
    ap.add_argument("--fast-aim", action="store_true", help="aim on the first close stereo ball match")
    ap.add_argument("--delay-ms", type=float, default=.95, help="--timing: measured mirror delay in ms (23:37 run)")
    ap.add_argument("--frame-us", type=float, default=450, help="--score: estimated processing time per frame in a poll (Pi 4B)")
    ap.add_argument("--q", type=float, default=dc.DEFAULT_Q, help="filter: white-jerk PSD, mm^2/s^5")
    ap.add_argument("--init-sv", type=float, default=3000.0, help="track start: speed uncertainty, mm/s")
    ap.add_argument("--init-sa", type=float, default=3e4, help="track start: acceleration uncertainty, mm/s^2")
    ap.add_argument("--reanchor-sv", type=float, default=1500.0, help="camera A's first frame: speed uncertainty, mm/s")
    a = ap.parse_args()
    if (a.timing or a.coverage) and (not np.isfinite(a.aim_us) or a.aim_us <= 0):
        ap.error("--aim-us must be positive")
    if not all(np.isfinite(v) and v >= 0 for v in (a.work_us, a.hold)):
        ap.error("--work-us and --hold must be finite and nonnegative")
    run = a.run[:-4] if a.run.endswith(".csv") else a.run
    for cdir in a.calib or ["calib/galvo-2026-12-15d-fast"]:
        S = stereo.Stereo.from_json(os.path.join(ROOT, cdir, "stereo.json"))
        cal_path = os.path.join(ROOT, cdir, "galvo.json")
        cal = None
        if (a.score or a.coverage) and os.path.exists(cal_path):
            with open(cal_path) as f:
                cal = galvo.Calibration.from_dict(json.load(f))
        if a.coverage and cal is None:
            ap.error("--coverage needs galvo.json in the calibration directory")
        coverage = Coverage(S, cal) if a.coverage else None
        timing = (TimingScore(a.aim_us, a.delay_ms * 1000, a.work_us, coverage, a.hold, a.fixed_hold)
                  if a.timing or a.coverage else None)
        score = AimScore(a.frame_us, cal if a.score else None, timing) if a.score or timing else None
        segs, why, per, st = replay(run, S, score=score, gate_nis=a.gate, lost_runs=a.lost_runs, a_lost_us=a.a_lost_ms * 1000,
                                    a_px=a.a_px, b_px=a.b_px, b_period_us=1e6 / a.fps, q=a.q, init_sv=a.init_sv,
                                    init_sa=a.init_sa, reanchor_sv=a.reanchor_sv, fast_aim=a.fast_aim)
        print(f"== {cdir}")
        if score:
            score.report()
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
        print(f"   stereo reversals {st.get('bounces', 0)}")
        print(f"   candidates {st['acq']}, confirmed {st['confirm_ok']}, not confirmed {st['confirm_fail']}")
        if a.fast_aim:
            print(f"   fast starts {st.get('fast_starts', 0)}")


if __name__ == "__main__":
    main()
