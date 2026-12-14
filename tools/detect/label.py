"""Semi-automatic ball labels for aimcam_crop -R recordings (docs/detection-plan.md, step 0).

The 3D track from follow3d_crop.py's log (pairs both cameras agreed on) is smoothed over the whole
run with a constant-acceleration Rauch-Tung-Striebel smoother (forward Kalman filter + backward
pass, per axis), split where measurements stop for more than --max-gap ms. The smoothed position is
projected into every recorded band frame of both cameras: the label is the ball's centre (640x400
px) and its radius f * R / Z. Frames more than --max-gap / 2 from the nearest measurement get no
label. Camera A's frames are put on camera B's clock through the pairs (seq_3B -> ts_4B).

Labels come from the same detector they will judge, but only through the other camera and the
smoothing: a frame where camera A missed the ball while camera B saw it still gets a label, but a
stretch where both missed for longer than --max-gap doesn't (so recall is measured where the ball
was tracked, not over every second it was in view).

usage: label.py RUN_DIR [--radius-mm 20] [--max-gap 60] [--out labels.npz]
  RUN_DIR holds bands_*_A/, bands_*_B/ and follow3d_crop_*.csv (as copied from the Pis).
"""
import argparse
import csv
import glob
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
import stereo  # noqa: E402

import bands  # noqa: E402

Q_MM = 1e10                 # white-jerk PSD, mm^2/s^5 (as follow3d_crop.py)
R_MM = (1.0, 1.0, 3.0)      # measurement error X, Y, Z (depth), mm


def _F(dt):
    return np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1]])


def _Q(dt, q):
    d2, d3, d4, d5 = dt ** 2, dt ** 3, dt ** 4, dt ** 5
    return q * np.array([[d5 / 20, d4 / 8, d3 / 6], [d4 / 8, d3 / 3, d2 / 2], [d3 / 6, d2 / 2, dt]])


def rts(t, z, r, q=Q_MM):
    """One axis: times t (s), measurements z (mm), variance r -> smoothed states (N, 3) at t."""
    n = len(t)
    xf, Pf, xp, Pp = np.zeros((n, 3)), np.zeros((n, 3, 3)), np.zeros((n, 3)), np.zeros((n, 3, 3))
    x = np.array([z[0], 0.0, 0.0])
    P = np.diag([r, 2000.0 ** 2, 3e4 ** 2])
    H = np.array([1.0, 0, 0])
    for i in range(n):
        if i:
            dt = t[i] - t[i - 1]
            F = _F(dt)
            x = F @ x
            P = F @ P @ F.T + _Q(dt, q)
        xp[i], Pp[i] = x, P
        S = P[0, 0] + r
        K = P[:, 0] / S
        x = x + K * (z[i] - x[0])
        P = P - np.outer(K, H @ P)
        xf[i], Pf[i] = x, P
    xs = xf.copy()
    Ps = Pf.copy()
    for i in range(n - 2, -1, -1):
        F = _F(t[i + 1] - t[i])
        C = Pf[i] @ F.T @ np.linalg.inv(Pp[i + 1])
        xs[i] = xf[i] + C @ (xs[i + 1] - xp[i + 1])
        Ps[i] = Pf[i] + C @ (Ps[i + 1] - Pp[i + 1]) @ C.T
    return xs


class Track:
    """Smoothed 3D track: segments of (t_us, states (N, 3 axes, 3))."""

    def __init__(self, t_us, P, max_gap_us):
        self.max_gap = max_gap_us
        self.segs = []
        cut = np.nonzero(np.diff(t_us) > max_gap_us)[0] + 1
        for a, b in zip(np.r_[0, cut], np.r_[cut, len(t_us)]):
            if b - a < 5:
                continue
            ts = t_us[a:b]
            s = (ts - ts[0]) / 1e6
            st = np.stack([rts(s, P[a:b, k], R_MM[k] ** 2) for k in range(3)], 1)
            self.segs.append((ts, st))
        self.t_all = np.concatenate([s[0] for s in self.segs]) if self.segs else np.zeros(0)

    def at(self, t):
        """Position (3,) at time t (us), or None if no measurement within max_gap / 2."""
        for ts, st in self.segs:
            if ts[0] - self.max_gap / 2 <= t <= ts[-1] + self.max_gap / 2:
                i = int(np.searchsorted(ts, t))
                cands = []
                for j in (i - 1, i):
                    if 0 <= j < len(ts) and abs(ts[j] - t) <= self.max_gap / 2:
                        dt = (t - ts[j]) / 1e6
                        F = _F(dt)
                        cands.append((abs(t - ts[j]), np.array([F[0] @ st[j, k] for k in range(3)])))
                if not cands:
                    return None
                if len(cands) == 1:
                    return cands[0][1]
                (d1, p1), (d2, p2) = cands
                return (p1 * d2 + p2 * d1) / (d1 + d2) if d1 + d2 > 0 else p1
        return None


def load_pairs(path):
    rows = list(csv.DictReader(open(path)))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run")
    ap.add_argument("--radius-mm", type=float, default=20.0)
    ap.add_argument("--max-gap", type=float, default=60.0, help="ms without a 3D measurement that splits the track")
    ap.add_argument("--outlier-mm", type=float, default=15.0)
    ap.add_argument("--calib", default="calib/galvo-2026-12-10b-fast")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    S = stereo.Stereo.from_json(os.path.join(ROOT, a.calib, "stereo.json"))
    log = sorted(glob.glob(os.path.join(a.run, "follow3d_crop_*.csv")))[-1]
    rows = load_pairs(log)
    seqB = np.array([int(r["seq_4B"]) for r in rows])
    tsB = np.array([int(r["ts_4B"]) for r in rows], float)
    seqA = np.array([int(r["seq_3B"]) for r in rows])
    used = np.array([r["used"] == "1" for r in rows])
    P = np.array([[float(r["X"]), float(r["Y"]), float(r["Z"])] for r in rows])
    ok = used & np.isfinite(P).all(1)
    t3, P3 = tsB[ok], P[ok]
    order = np.argsort(t3)
    t3, P3 = t3[order], P3[order]
    # two passes: smooth, drop measurements far from the smoothed track, smooth again
    tr = Track(t3, P3, a.max_gap * 1e3)
    res = np.array([np.linalg.norm(P3[i] - p) if (p := tr.at(t3[i])) is not None else 0.0 for i in range(len(t3))])
    keep = res < a.outlier_mm
    tr = Track(t3[keep], P3[keep], a.max_gap * 1e3)
    print(f"{log}: {len(rows)} pairs, {ok.sum()} used 3D points, {(~keep).sum()} dropped as outliers "
          f"(> {a.outlier_mm} mm), {len(tr.segs)} track segments covering "
          f"{sum((s[0][-1] - s[0][0]) for s in tr.segs) / 1e6:.1f} s", file=sys.stderr)
    # camera A's seq -> camera B's clock
    o = np.argsort(seqA)
    sA, tA = seqA[o], tsB[o]
    out = {}
    for cam in "AB":
        d = sorted(glob.glob(os.path.join(a.run, f"bands_*_{cam}")))[-1]
        if not os.path.exists(os.path.join(d, "bands.bin")):
            print(f"camera {cam}: no bands.bin in {d}", file=sys.stderr)
            continue
        bs = bands.read_bands(d)
        n = len(bs)
        lab = np.full((n, 3), np.nan)
        meta = np.zeros((n, 5), np.int64)                  # seq, ts (own clock), y0, h, flags
        tB = np.full(n, np.nan)
        for i, b in enumerate(bs):
            meta[i] = (b.seq, b.ts, b.y0, b.h, b.flags)
            if b.flags & bands.F_LEARN:
                continue
            t = float(b.ts) if cam == "B" else float(np.interp(b.seq, sA, tA, left=np.nan, right=np.nan))
            if not np.isfinite(t):
                continue
            tB[i] = t
            p = tr.at(t)
            if p is None:
                continue
            uA, vA, uB, vB = S.project(p[None, :])
            u12, v12 = (uA[0], vA[0]) if cam == "A" else (uB[0], vB[0])
            Z = p[2] if cam == "A" else float(((p - S.t) @ S.R)[2])
            f12 = S.KA[1, 1] if cam == "A" else S.KB[1, 1]
            lab[i] = ((u12 - 0.5) / 2, (v12 - 0.5) / 2, f12 / 2 * a.radius_mm / Z)
        out[cam + "_meta"], out[cam + "_lab"], out[cam + "_tB"] = meta, lab, tB
        nl = np.isfinite(lab[:, 0]).sum()
        inb = np.isfinite(lab[:, 0]) & (lab[:, 1] - lab[:, 2] >= meta[:, 2]) & (lab[:, 1] + lab[:, 2] < meta[:, 2] + meta[:, 3]) \
            & (lab[:, 0] - lab[:, 2] >= 0) & (lab[:, 0] + lab[:, 2] < 640)
        print(f"camera {cam}: {n} recorded frames, {nl} labelled, {inb.sum()} with the ball wholly inside the band",
              file=sys.stderr)
    dst = a.out or os.path.join(a.run, "labels.npz")
    np.savez_compressed(dst, **out)
    print(f"labels: {dst}", file=sys.stderr)


if __name__ == "__main__":
    main()
