"""Camera B's rotation from checkerboard pairs (docs/calibration.md step 1), with each camera's own
intrinsics (step 0). Writes calib/<name>/stereo.json in the trackers' model (tools/stereo/stereo.py):
lens positions from the CAD (165 mm apart), camera B's pitch / yaw / roll fitted.

One least-squares fit over all pairs: camera B's 3 angles, the board's square size (mm; the tablet
board's is unknown, and the CAD baseline sets the scale) and each pair's board pose, against the
reprojection error of every corner in both cameras. Pairs whose error is > 3x the median are dropped
and the fit repeated. Unlike the laser-spot fit this also pins yaw (the depth scale).

usage: python3 stereo_solve.py <pairs dir> --cal-a calib/<A>/calibration.json --cal-b calib/<B>/calibration.json
                               [--save <name>] [--square-mm 0 (fit it)]
A = the stereo calibration's camera A = Pi 3B, B = Pi 4B (stereo_capture.py's names).
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
import stereo as st  # noqa: E402

PAT = (9, 6)
OBJ = np.zeros((PAT[0] * PAT[1], 3))
OBJ[:, :2] = np.mgrid[0:PAT[0], 0:PAT[1]].T.reshape(-1, 2)     # unit squares, as calib_solve.py


def project(S, P):
    """Points in A's frame -> (uA, vA, uB, vB), as Stereo.project."""
    return S.project(P)


def residuals(x, S, uvA, uvB, fixed_sq):
    S.set_rotation(*x[:3])
    sq = fixed_sq or np.exp(x[3])
    out = []
    for i in range(len(uvA)):
        rv, t = x[4 + 6 * i:7 + 6 * i], x[7 + 6 * i:10 + 6 * i]
        P = OBJ * sq @ Rotation.from_rotvec(rv).as_matrix().T + t
        ua, va, ub, vb = project(S, P)
        out += [ua - uvA[i][:, 0], va - uvA[i][:, 1], ub - uvB[i][:, 0], vb - uvB[i][:, 1]]
    return np.concatenate(out)


def init_poses(S, uvA, uvB):
    """Board pose per pair in A (unit squares) by PnP, the square size from B's PnP and the CAD baseline."""
    import cv2
    poses, scales = [], []
    for a, b in zip(uvA, uvB):
        oka, ra, ta = cv2.solvePnP(OBJ, a.reshape(-1, 1, 2), S.KA, S.dA)
        okb, rb, tb = cv2.solvePnP(OBJ, b.reshape(-1, 1, 2), S.KB, S.dB)
        # board origin: ta * s in A = R tb * s + t  ->  s = |t| / |ta - R tb|
        scales.append(np.linalg.norm(S.t) / np.linalg.norm(ta.ravel() - S.R @ tb.ravel()))
        poses.append((ra.ravel(), ta.ravel()))
    s = float(np.median(scales))
    return s, [(r, t * s) for r, t in poses]


def fit(S, uvA, uvB, sq0, poses, fixed_sq=0.0):
    x0 = np.r_[S.pitch, S.yaw, S.roll, np.log(sq0), np.concatenate([np.r_[r, t] for r, t in poses])]
    r = least_squares(residuals, x0, args=(S, uvA, uvB, fixed_sq), loss="soft_l1", f_scale=1.0, x_scale="jac")
    S.set_rotation(*r.x[:3])
    J = r.jac
    try:
        cov = np.linalg.inv(J.T @ J) * np.mean(r.fun ** 2)
        sd = np.sqrt(np.diag(cov)[:4])
    except np.linalg.LinAlgError:
        sd = np.full(4, np.nan)
    per = r.fun.reshape(len(uvA), 4, -1)
    rmsA = np.sqrt((per[:, :2] ** 2).sum(1).mean(1))
    rmsB = np.sqrt((per[:, 2:] ** 2).sum(1).mean(1))
    return r.x, sd, rmsA, rmsB


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pairs")
    ap.add_argument("--cal-a", required=True, help="camera A's (Pi 3B) calibration.json")
    ap.add_argument("--cal-b", required=True, help="camera B's (Pi 4B) calibration.json")
    ap.add_argument("--square-mm", type=float, default=0.0, help="board square size if measured (0 = fit it)")
    ap.add_argument("--save", help="write calib/<name>/stereo.json")
    a = ap.parse_args()
    import cv2
    root = st.ROOT
    absp = lambda p: p if os.path.isabs(p) else os.path.join(root, p)   # noqa: E731
    S = st.Stereo(cal_A=absp(a.cal_a), cal_B=absp(a.cal_b))
    names, uvA, uvB = [], [], []
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01)
    for f in sorted(glob.glob(os.path.join(a.pairs, "pair_*.json"))):
        d = json.load(open(f))
        n = os.path.basename(f)[5:-5]
        cs = []
        for k in "AB":
            img = cv2.imread(os.path.join(a.pairs, f"{k}_{n}.jpg"), cv2.IMREAD_GRAYSCALE)
            c = np.array(d[k], np.float32).reshape(-1, 1, 2)
            cs.append(cv2.cornerSubPix(img, c, (5, 5), (-1, -1), crit).reshape(-1, 2).astype(float))
        names.append(n)
        uvA.append(cs[0])
        uvB.append(cs[1])
    if len(names) < 5:
        sys.exit(f"only {len(names)} pairs in {a.pairs}: need at least 5 (better 15-20)")
    sq0, poses = init_poses(S, uvA, uvB)
    print(f"{len(names)} pairs; start: CAD angles, square {sq0:.2f} mm from PnP + CAD baseline")
    x, sd, rA, rB = fit(S, uvA, uvB, sq0, poses, a.square_mm)
    bad = (rA + rB) / 2 > 3 * np.median((rA + rB) / 2)
    if bad.any():
        print("dropped:", ", ".join(f"pair {n} ({(ra + rb) / 2:.2f} px)" for n, ra, rb, b in zip(names, rA, rB, bad) if b))
        keep = ~bad
        names = [n for n, k in zip(names, keep) if k]
        uvA = [u for u, k in zip(uvA, keep) if k]
        uvB = [u for u, k in zip(uvB, keep) if k]
        S.set_rotation(0, 0, 0)
        sq0, poses = init_poses(S, uvA, uvB)
        x, sd, rA, rB = fit(S, uvA, uvB, sq0, poses, a.square_mm)
    sq = a.square_mm or float(np.exp(x[3]))
    deg = np.degrees
    print(f"camera B pitch {deg(x[0]):+.3f} (+-{deg(sd[0]):.3f}), yaw {deg(x[1]):+.3f} (+-{deg(sd[1]):.3f}), "
          f"roll {deg(x[2]):+.3f} (+-{deg(sd[2]):.3f}) deg")
    print(f"board square {sq:.2f} mm" + ("" if a.square_mm else f" (fitted, +-{sq * sd[3]:.2f}; measure it on the tablet to check the CAD baseline)"))
    print(f"reprojection RMS: camera A {np.sqrt(np.mean(rA ** 2)):.3f} px, camera B {np.sqrt(np.mean(rB ** 2)):.3f} px "
          f"over {len(names)} pairs (worst pair {max(rA.max(), rB.max()):.2f} px)")
    dists = [np.linalg.norm(x[7 + 6 * i:10 + 6 * i]) for i in range(len(names))]
    print(f"board distance {min(dists) / 1000:.2f}-{max(dists) / 1000:.2f} m")
    if a.save:
        dst = os.path.join(root, "calib", a.save)
        os.makedirs(dst, exist_ok=True)
        rel = lambda p: os.path.relpath(p, root).replace(os.sep, "/")   # noqa: E731
        json.dump(dict(pitch_deg=float(deg(x[0])), roll_deg=float(deg(x[2])), yaw_deg=float(deg(x[1])),
                       cal_A=rel(S.cal_A), cal_B=rel(S.cal_B),
                       note="checkerboard stereo (stereo_solve.py): each camera's own intrinsics, camera B's "
                            "rotation from board pairs seen by both, CAD lens positions (165 mm baseline)",
                       sd_deg=[float(deg(sd[0])), float(deg(sd[1])), float(deg(sd[2]))],
                       reproj_rms_px=[float(np.sqrt(np.mean(rA ** 2))), float(np.sqrt(np.mean(rB ** 2)))],
                       square_mm=sq, pairs=len(names), source=rel(os.path.abspath(a.pairs))),
                  open(os.path.join(dst, "stereo.json"), "w"), indent=2)
        print(f"saved calib/{a.save}/stereo.json")


if __name__ == "__main__":
    main()
