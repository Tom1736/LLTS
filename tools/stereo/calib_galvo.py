"""Galvo calibration (docs/calibration.md step 2) from a rig.py run, plus a provisional stereo
pitch/roll from the same spots.

Stereo: the doc fits camera B's pitch, roll and yaw from the checkerboard (step 1). Until that is
done, pitch and roll are fitted here from the epipolar error of the laser spots, which does not
involve the galvo at all. Yaw stays at the CAD value: it is not visible in the epipolar error, and
in the galvo fit it trades against the galvo X offset (the doc's reason for keeping laser spots out
of the stereo fit).

usage: python3 calib_galvo.py <run_dir> [--save <name>]
  fits on rows tagged "grid", checks on rows tagged "holdout", watches rows tagged "centre"
  --save writes calib/<name>/stereo.json and calib/<name>/galvo.json
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galvo as gv  # noqa: E402
import rig  # noqa: E402
import stereo as st  # noqa: E402


def arrays(rows, tag=None):
    rows = [r for r in rows if (tag is None or r["tag"] == tag) and not np.isnan(r["uA"]) and not np.isnan(r["uB"])]
    V = np.array([[r["dac_x"], r["dac_y"]] for r in rows])
    uv = np.array([[r["uA"], r["vA"], r["uB"], r["vB"]] for r in rows])
    t = np.array([r["t"] for r in rows])
    return V, uv, t


def fit_pitch_roll(S, uv):
    def res(p):
        S.set_rotation(p[0], S.yaw, p[1])
        return S.epipolar_px(*uv.T)
    r = least_squares(res, [0.0, 0.0])
    J = r.jac
    cov = np.linalg.inv(J.T @ J) * np.var(r.fun, ddof=2)
    S.set_rotation(r.x[0], S.yaw, r.x[1])
    return r.x, np.sqrt(np.diag(cov))


def report_points(cal, V, P, label):
    miss = np.array([cal.miss_mm(*v, p) for v, p in zip(V, P)])
    aimed = np.array([cal.aim(p) for p in P])
    dV = aimed - V
    rng = np.linalg.norm(P - cal.g.m2, axis=1)
    mrad = miss / rng * 1e3
    print(f"  {label}: n={len(V)}  beam miss RMS {np.sqrt((miss ** 2).mean()):.2f} mm, max {miss.max():.2f} mm "
          f"(= {np.sqrt((mrad ** 2).mean()):.2f} mrad RMS, {mrad.max():.2f} mrad max; "
          f"{np.sqrt((mrad ** 2).mean()) * 3:.1f} mm RMS at 3 m)")
    print(f"  {'':{len(label)}}  code error when aiming at the spot: ch0 RMS {1e3 * np.sqrt((dV[:, 0] ** 2).mean()):.1f} mV, "
          f"ch1 RMS {1e3 * np.sqrt((dV[:, 1] ** 2).mean()):.1f} mV")
    return miss, mrad, dV


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--save")
    a = ap.parse_args()
    rows = rig.load(a.run)
    Vg, uvg, _ = arrays(rows, "grid")
    Vh, uvh, _ = arrays(rows, "holdout")
    Vc, uvc, tc = arrays(rows, "centre")
    print(f"{len(rows)} captures, spot found in both cameras: grid {len(Vg)}, holdout {len(Vh)}, centre {len(Vc)}")

    # ---- stereo --------------------------------------------------------------------------------
    S = st.Stereo()
    allv = np.r_[uvg, uvh]
    e0 = S.epipolar_px(*allv.T)
    print(f"\nstereo, CAD only: epipolar error mean {e0.mean():+.2f} px, sd {e0.std():.2f} px")
    (pitch, roll), (sp, sr) = fit_pitch_roll(S, uvg)
    e1 = S.epipolar_px(*allv.T)
    eh = S.epipolar_px(*uvh.T)
    print(f"stereo, pitch/roll fitted on grid spots: pitch {np.degrees(pitch):+.3f} deg (+-{np.degrees(sp):.3f}), "
          f"roll {np.degrees(roll):+.3f} deg (+-{np.degrees(sr):.3f}), yaw = CAD")
    print(f"  epipolar error: all {np.sqrt((e1 ** 2).mean()):.3f} px RMS, max {np.abs(e1).max():.3f}; "
          f"holdout {np.sqrt((eh ** 2).mean()):.3f} px RMS")

    Pg, gapg = S.triangulate(*uvg.T)
    Ph, gaph = S.triangulate(*uvh.T)
    Pc, _ = S.triangulate(*uvc.T)
    print(f"  ray gap after fit: {gapg.mean():.3f} mm mean, {gapg.max():.3f} max")

    # wall plane
    c = Pg.mean(0)
    n = np.linalg.svd(Pg - c)[2][2]
    n *= np.sign(n[2])
    print(f"  wall: {abs(c @ n):.1f} mm from camera A along the normal, flatness RMS {((Pg - c) @ n).std():.2f} mm")

    # ---- galvo, step 2 -------------------------------------------------------------------------
    cal, T = gv.fit(Vg, Pg)
    names = ["M1 (lower, horizontal)", "M2 (upper, vertical)"]
    print("\ngalvo fit (4 numbers):")
    for k in (0, 1):
        ch = cal.chan[k]
        lin = T[:, k] - cal.gain[k] * (Vg[:, ch] - cal.offset[k])
        print(f"  {names[k]}: DAC ch{ch}, gain {np.degrees(cal.gain[k]):+.4f} deg/V mechanical "
              f"({2 * np.degrees(abs(cal.gain[k])):.3f} deg/V optical), offset {cal.offset[k]:.4f} V "
              f"(= {np.degrees(cal.gain[k] * (5 - cal.offset[k])):+.3f} deg mirror at 5 V), "
              f"line residual {1e3 * lin.std():.3f} mrad")
    print(f"  optical range at +-5 V: {2 * np.degrees(abs(cal.gain[0])) * 5:.1f} deg horizontal, "
          f"{2 * np.degrees(abs(cal.gain[1])) * 5:.1f} deg vertical (half angles)")
    mg, _, _ = report_points(cal, Vg, Pg, "fit points ")
    mh, _, _ = report_points(cal, Vh, Ph, "held-out   ")

    # residual pattern on the fit points: angle residuals vs position
    Tp = np.array([cal.angles(*v) for v in Vg])
    dT = T - Tp
    X = np.c_[np.ones(len(Vg)), Tp[:, 0], Tp[:, 1], Tp[:, 0] * Tp[:, 1], Tp[:, 0] ** 2, Tp[:, 1] ** 2]
    for k in (0, 1):
        coef, *_ = np.linalg.lstsq(X, dT[:, k], rcond=None)
        rest = dT[:, k] - X @ coef
        print(f"  residual {names[k][:2]}: RMS {1e3 * dT[:, k].std():.3f} mrad; explained by "
              f"[1, t1, t2, t1*t2, t1^2, t2^2] -> {1e3 * rest.std():.3f} mrad, coef {np.round(coef, 4)}")

    # ---- drift on the centre code -------------------------------------------------------------
    if len(Pc):
        d = Pc - Pc[0]
        print(f"\ncentre code over {tc[-1] - tc[0]:.0f} s ({len(Pc)} visits): spread "
              f"{np.linalg.norm(Pc - Pc.mean(0), axis=1).max():.2f} mm max from the mean, "
              f"last-first {np.round(d[-1], 2)} mm")

    if a.save:
        out = os.path.join(st.ROOT, "calib", a.save)
        os.makedirs(out, exist_ok=True)
        rel = lambda p: os.path.relpath(p, st.ROOT)  # noqa: E731
        json.dump(dict(pitch_deg=float(np.degrees(pitch)), roll_deg=float(np.degrees(roll)), yaw_deg=0.0,
                       cal_A=rel(S.cal_A), cal_B=rel(S.cal_B),
                       note="PROVISIONAL: pitch/roll from laser-spot epipolar error, yaw = CAD, "
                            "both cameras use the Pi Zero's intrinsics. Replace with step 0/1 (checkerboard).",
                       epipolar_rms_px=float(np.sqrt((e1 ** 2).mean())), source=os.path.relpath(a.run, st.ROOT)),
                  open(f"{out}/stereo.json", "w"), indent=2)
        json.dump(dict(cal.to_dict(), mirror=["M1 lower, horizontal scan", "M2 upper, vertical scan"],
                       model="mirror angle [rad] = gain * (dac_volts[channel] - offset); optical = 2 x mirror",
                       geometry="CAD (llts_head.scad), mirror gap 10.5 mm, frame = camera A",
                       holdout_miss_rms_mm=float(np.sqrt((mh ** 2).mean())),
                       source=os.path.relpath(a.run, st.ROOT)),
                  open(f"{out}/galvo.json", "w"), indent=2)
        json.dump(dict(point=c.tolist(), normal=n.tolist(), frame="camera A, mm",
                       note="plane through the grid spots, used by sim_laser.py"),
                  open(f"{out}/wall.json", "w"), indent=2)
        print(f"\nsaved {out}/stereo.json, galvo.json, wall.json")


if __name__ == "__main__":
    main()
