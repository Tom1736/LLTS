"""Analysis of a campaign.py run: calibration (docs/calibration.md step 2, provisional stereo
pitch/roll), its check, and the variability of the system.

Writes <campaign>/results.json, <campaign>/summary.txt and figures, and the calibration into
calib/<name>/ (stereo.json, galvo.json, wall.json) with --save <name>.

usage: python3 analyse_campaign.py <campaign_dir> [--save <name>] [--stereo calib/<x>/stereo.json]
                                   [--distance mm]
--distance: camera B's yaw from a measured distance instead of the CAD value: the laser spots within
100 px of camera A's image centre are triangulated at that distance from camera A (median). The
epipolar error barely constrains yaw (a horizontal baseline), and a wrong yaw scales every depth.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fastrig  # noqa: E402
import galvo as gv  # noqa: E402
import stereo as st  # noqa: E402

OUT = []
DIM_FRACTION = 0.35   # spots whose peak is below this fraction of the run's median peak are dropped


def say(s=""):
    print(s)
    OUT.append(s)


def rms(x):
    x = np.asarray(x, float)
    return float(np.sqrt(np.nanmean(x ** 2)))


class Run:
    """One run: plan, per-step medians in both cameras, approach state per channel."""

    def __init__(self, d, settle_ms=20):
        self.dir = d
        self.res = fastrig.match(d, settle_ms)
        self.steps = self.res["steps"]
        self.V = np.array([[s[3], s[4]] for s in self.steps])
        self.tag = np.array([s[5] for s in self.steps])
        A, B = self.res["A"], self.res["B"]
        self.uv = np.c_[A[:, 0], A[:, 1], B[:, 0], B[:, 1]]
        self.n = np.minimum(A[:, 4], B[:, 4])
        self.peak = np.c_[A[:, 5], B[:, 5]]
        # approach direction of each channel: sign of its last change before (and at) this step
        S = np.zeros_like(self.V)
        last = [0, 0]
        for i in range(len(self.V)):
            for c in (0, 1):
                d = self.V[i, c] - (self.V[i - 1, c] if i else self.V[i, c])
                if abs(d) > 1e-6:
                    last[c] = int(np.sign(d))
                S[i, c] = last[c]
        self.S = S
        # size of the last move per channel (for minor-loop effects)
        self.ok = (self.n >= 3) & np.all(np.isfinite(self.uv), 1)
        # A spot far dimmer than the run's usual one is not the beam's own spot: once the beam leaves a
        # camera's picture, a faint reflection elsewhere is found instead (2026-12-15, DAC ch0 = 9 V at a
        # 0.6 m wall: peak 40 against 255, and 80 mm off; it spoilt the whole galvo fit).
        med = np.nanmedian(np.where(self.ok[:, None], self.peak, np.nan), 0)
        self.dim = self.ok & np.any(self.peak < DIM_FRACTION * med, 1)
        self.ok &= ~self.dim

    def sel(self, prefix):
        return self.ok & np.array([t.startswith(prefix) for t in self.tag])


def fit_pitch_roll(S, uv):
    def res(p):
        S.set_rotation(p[0], S.yaw, p[1])
        return S.epipolar_px(*uv.T)
    r = least_squares(res, [S.pitch, S.roll])
    S.set_rotation(r.x[0], S.yaw, r.x[1])
    cov = np.linalg.inv(r.jac.T @ r.jac) * np.var(r.fun, ddof=2)
    return r.x, np.sqrt(np.diag(cov))


def fit_yaw_to_distance(S, uv, dist_mm):
    """Yaw (pitch/roll refitted for each) so that the spots near camera A's centre lie at dist_mm."""
    near = np.hypot(uv[:, 0] - 640, uv[:, 1] - 400) < 100
    if near.sum() < 3:
        near = np.argsort(np.hypot(uv[:, 0] - 640, uv[:, 1] - 400))[:5]

    def dist(yaw):
        S.set_rotation(S.pitch, yaw, S.roll)
        fit_pitch_roll(S, uv)
        P, _ = S.triangulate(*uv[near].T)
        return float(np.median(np.linalg.norm(P, axis=1)))
    lo, hi = np.radians(-6.0), np.radians(8.0)          # distance falls as yaw grows
    for _ in range(40):
        mid = (lo + hi) / 2
        d = dist(mid)
        if not np.isfinite(d) or d > dist_mm or d < 0:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2, dist((lo + hi) / 2), int(np.size(uv[near]) // 4)


def check(cal, V, P, S, label):
    miss = np.array([cal.miss_mm(*v, p, s) for v, p, s in zip(V, P, S)])
    rng = np.linalg.norm(P - cal.g.m2, axis=1)
    mrad = miss / rng * 1e3
    say(f"    {label:34s} n={len(V):4d}  miss RMS {rms(miss):5.2f} mm, max {miss.max():5.2f} mm  "
        f"| {rms(mrad):5.2f} mrad RMS -> {3 * rms(mrad):5.1f} mm RMS at 3 m")
    return dict(n=len(V), miss_rms_mm=rms(miss), miss_max_mm=float(miss.max()), mrad_rms=rms(mrad))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("campaign")
    ap.add_argument("--save")
    ap.add_argument("--stereo", help="use this stereo.json instead of fitting pitch/roll")
    ap.add_argument("--distance", type=float, help="measured distance (mm) from camera A to the wall at "
                    "its image centre: camera B's yaw from it instead of the CAD value")
    a = ap.parse_args()
    C = a.campaign
    runs = {n: Run(os.path.join(C, n)) for n in sorted(os.listdir(C)) if os.path.exists(os.path.join(C, n, "galvo.txt"))}
    out = {"runs": {}}
    say(f"campaign {C}: runs {', '.join(runs)}")
    for n, r in runs.items():
        tgt = ~np.isin(r.tag, ["pre", "away"])
        say(f"  {n:8s} targets with >=3 frames in both cameras: {int((r.ok & tgt).sum())}/{int(tgt.sum())}"
            + (f" ({int((r.dim & tgt).sum())} more dropped as too dim: not the beam's own spot)" if (r.dim & tgt).any() else ""))
        say(f"  {'':8s} {fastrig.summary(r.res).splitlines()[0]}")
        for line in fastrig.summary(r.res).splitlines()[1:]:
            say(f"  {'':8s} {line}")
        out["runs"][n] = dict(latency_ms=[r.res["latency_A_ms"], r.res["latency_B_ms"]],
                              fps=[r.res["fps_A"], r.res["fps_B"]], clock=r.res["clock"],
                              steps_ok=int(r.ok.sum()), steps=len(r.ok))

    G = runs["grid"]
    gi = G.sel("g")
    # ---------------------------------------------------------------- stereo (provisional)
    if a.stereo:
        say(f"\n== stereo from {a.stereo} (laser spots only checked against it)")
        S = st.Stereo.from_json(a.stereo)
    else:
        say("\n== stereo (provisional: pitch/roll from laser-spot epipolar error, yaw = CAD, borrowed intrinsics)")
        S = st.Stereo()
        e0 = S.epipolar_px(*G.uv[gi].T)
        say(f"  CAD only: epipolar {e0.mean():+.2f} px mean, {e0.std():.2f} px sd")
        (pitch, roll), (sp, sr) = fit_pitch_roll(S, G.uv[gi])
        say(f"  camera B pitch {np.degrees(pitch):+.3f} deg (+-{np.degrees(sp):.3f}), roll {np.degrees(roll):+.3f} deg (+-{np.degrees(sr):.3f})")
        if a.distance:
            P0, _ = S.triangulate(*G.uv[gi].T)
            c = np.argmin(np.hypot(G.uv[gi, 0] - 640, G.uv[gi, 1] - 400))
            say(f"  with the CAD yaw the spot nearest camera A's centre is {np.linalg.norm(P0[c]):.0f} mm away")
            yaw, d, nn = fit_yaw_to_distance(S, G.uv[gi], a.distance)
            say(f"  camera B yaw {np.degrees(yaw):+.3f} deg from the measured distance {a.distance:.0f} mm "
                f"({nn} spots near camera A's centre at {d:.0f} mm); pitch {np.degrees(S.pitch):+.3f}, roll {np.degrees(S.roll):+.3f}")
            for dd in (a.distance - 200, a.distance + 200):
                S2 = st.Stereo(S.pitch, S.yaw, S.roll)
                y2, _, _ = fit_yaw_to_distance(S2, G.uv[gi], dd)
                say(f"    at {dd:.0f} mm it would be {np.degrees(y2):+.3f} deg")
    e = S.epipolar_px(*G.uv[gi].T)
    u, v = (G.uv[gi, 0] - 640) / 640, (G.uv[gi, 1] - 400) / 400
    X = np.c_[np.ones_like(u), u, v, u * v, u * u, v * v]
    cf, *_ = np.linalg.lstsq(X, e, rcond=None)
    say(f"  epipolar error {rms(e):.3f} px RMS (max {np.abs(e).max():.2f}); smooth part [1,u,v,uv,u2,v2] {cf.round(2)}, "
        f"left after it {np.std(e - X @ cf):.3f} px")
    out["stereo"] = dict(pitch_deg=float(np.degrees(S.pitch)), roll_deg=float(np.degrees(S.roll)),
                         epipolar_rms_px=rms(e), epipolar_after_smooth_px=float(np.std(e - X @ cf)))

    def tri(r, m):
        P, gap = S.triangulate(*r.uv[m].T)
        return P, gap

    Pg, gap = tri(G, gi)
    # wall plane, robust: a few spots that pair wrongly between the cameras land far off it
    keep = np.ones(len(Pg), bool)
    for _ in range(5):
        c0 = np.median(Pg[keep], 0)
        nrm = np.linalg.svd(Pg[keep] - c0)[2][2]
        nrm *= np.sign(nrm[2])
        d = (Pg - c0) @ nrm
        keep = np.abs(d - np.median(d[keep])) < 4 * 1.4826 * np.median(np.abs(d[keep] - np.median(d[keep]))) + 1.0
    say(f"  ray gap {np.median(gap):.2f} mm median; wall {abs(c0 @ nrm):.1f} mm from camera A, flatness RMS "
        f"{d[keep].std():.2f} mm ({int(keep.sum())} of {len(Pg)} spots; the rest are more than 4 MAD off it)")

    # ---------------------------------------------------------------- galvo fit (step 2)
    say("\n== galvo, step 2 (fit on 'grid', all four approach directions)")
    Vg, Sg = G.V[gi], G.S[gi]
    models = {}
    cal4, T4 = gv.fit(Vg, Pg)
    models["4: gain+offset"] = cal4
    cal5, T5 = gv.fit_with_roll(Vg, Pg)
    models["5: + galvo roll"] = cal5
    cal7, T7 = gv.fit_with_roll(Vg, Pg, Sg)
    models["7: + roll + hysteresis"] = cal7
    names = ["M1 (lower, horizontal)", "M2 (upper, vertical)"]
    for k in (0, 1):
        say(f"  {names[k]}: DAC ch{cal7.chan[k]}, gain {2 * np.degrees(abs(cal7.gain[k])):.4f} deg/V optical, "
            f"offset {cal7.offset[k]:.4f} V, hysteresis half band {1e3 * 2 * abs(cal7.hyst[k]):.3f} mrad optical "
            f"(= {abs(cal7.hyst[k] / cal7.gain[k]) * 1e3:.1f} mV of code)")
    say(f"  galvo roll {np.degrees(cal7.g.roll):+.3f} deg")
    H = runs.get("holdout")
    hi = H.sel("h") if H else None
    Ph = tri(H, hi)[0] if H else None
    out["galvo"] = {}
    for name, cal in models.items():
        use_s = "hysteresis" in name
        say(f"  model {name}:")
        rf = check(cal, Vg, Pg, Sg if use_s else np.zeros_like(Vg), "fit points (grid)")
        rh = check(cal, H.V[hi], Ph, H.S[hi] if use_s else np.zeros_like(H.V[hi]), "held-out (random order)") if H else None
        out["galvo"][name] = dict(cal.to_dict(), fit=rf, holdout=rh)
    # residual pattern of the full model
    R7 = gv.residual(cal7, Vg, T7, Sg)
    Tp = T7 - R7
    X = np.c_[np.ones(len(Vg)), Tp[:, 0], Tp[:, 1], Tp[:, 0] * Tp[:, 1], Tp[:, 0] ** 2, Tp[:, 1] ** 2]
    for k in (0, 1):
        cf, *_ = np.linalg.lstsq(X, R7[:, k], rcond=None)
        say(f"  residual {names[k][:2]} (7-number model): {1e3 * R7[:, k].std():.3f} mrad; smooth part "
            f"[1,t1,t2,t1t2,t1^2,t2^2] {cf.round(4)}; left {1e3 * np.std(R7[:, k] - X @ cf):.3f} mrad")
    # cross-validation over approach directions
    say("  approach cross-check (7-number model fitted on one approach, checked on the others):")
    for tag in ("g--", "g++"):
        m = np.array([t == tag for t in G.tag[gi]])
        c_, _ = gv.fit_with_roll(Vg[m], Pg[m], None)
        for other in ("g--", "g-+", "g+-", "g++"):
            mo = np.array([t == other for t in G.tag[gi]])
            miss = np.array([c_.miss_mm(*v, p) for v, p in zip(Vg[mo], Pg[mo])])
            say(f"    fit {tag} -> {other}: miss RMS {rms(miss):.2f} mm")

    # ---------------------------------------------------------------- hysteresis vs step size
    if "hyst" in runs:
        say("\n== hysteresis vs step size (mirror angles from the triangulated spot, mrad optical)")
        Hy = runs["hyst"]
        rows = {}
        for i in np.where(Hy.ok)[0]:
            t = Hy.tag[i]
            if not t.startswith("hy_") or t == "hy_start":
                continue
            _, cx, cy, ch, amp, frm = t.split("_")
            rows.setdefault((float(cx), float(cy), int(ch[2]), float(amp)), {}).setdefault(frm, []).append(Hy.uv[i])
        out["hysteresis"] = []
        say(f"  {'code':9s} {'ch':3s} {'step V':>7s} | {'band of its mirror':>18s} | {'other mirror':>12s}")
        for (cx, cy, ch, amp), d in sorted(rows.items()):
            if "from+" not in d or "from-" not in d:
                continue
            T = {}
            for frm in ("from+", "from-"):
                P, _ = S.triangulate(*np.mean(d[frm], 0))
                T[frm] = cal7.g.angles_for(P)
            diff = 2e3 * (T["from+"] - T["from-"])          # optical mrad, per mirror
            k = cal7.chan.index(ch)
            say(f"  {cx:g},{cy:g}{'':5s} {ch:<3d} {amp:7.2f} | {diff[k]:+18.3f} | {diff[1 - k]:+12.3f}")
            out["hysteresis"].append(dict(code=[cx, cy], channel=ch, step_V=amp, band_mrad_optical=float(diff[k]),
                                          other_mirror_mrad_optical=float(diff[1 - k])))

    # ---------------------------------------------------------------- settling
    if "settle" in runs:
        say("\n== step response (camera B, 640x400): time from the first frame that moved to the last frame "
            "outside +-0.3 px of the final position (frame period limits the resolution)")
        St = runs["settle"]
        t, tr = St.res["t_B"], St.res["track_B"]
        per = St.res["B"]
        lat = St.res["latency_B_ms"] * 1e3
        g = St.steps
        out["settle"] = []
        for i, s_ in enumerate(g):
            if not s_[5].startswith("st_ch") or i == 0:
                continue
            start, final = per[i - 1][:2], per[i][:2]
            step = np.linalg.norm(final - start)
            t_end = g[i + 1][1] + lat - 5e3 if i + 1 < len(g) else s_[2] + lat + 200e3
            m = (t >= s_[1] + lat - 20e3) & (t < t_end) & (tr[:, 2] >= 0)
            tt, pos = t[m], tr[m][:, 2:4]
            if step < 0.5 or len(tt) < 10:
                continue
            moved = np.where(np.linalg.norm(pos - start, axis=1) > 0.1 * step)[0]
            if not len(moved):
                continue
            i0 = moved[0]
            out_band = np.where(np.linalg.norm(pos - final, axis=1) > max(0.3, 0.02 * step))[0]
            out_band = out_band[out_band >= i0]
            settle = (tt[out_band[-1] + 1] - tt[i0]) / 1e3 if len(out_band) and out_band[-1] + 1 < len(tt) else 0.0
            proj = (pos[i0:] - start) @ (final - start) / step
            over = (proj.max() - step) / step * 100
            dt = np.median(np.diff(tt)) / 1e3
            out["settle"].append(dict(tag=s_[5], step_px=float(step), settle_ms=float(settle), overshoot_pct=float(over),
                                      ramp_ms=(s_[2] - s_[1]) / 1e3, frame_ms=float(dt)))
            say(f"  {s_[5]:18s} step {step:6.1f} px  DAC ramp {(s_[2] - s_[1]) / 1e3:4.1f} ms  settled {settle:5.1f} ms "
                f"after first motion  overshoot {over:+5.1f} %  (frames every {dt:.1f} ms)")

    # ---------------------------------------------------------------- static
    if "static" in runs:
        say("\n== static hold at the centre (8 s each)")
        Sr = runs["static"]
        out["static"] = {}
        for i, s in enumerate(Sr.steps):
            if not s[5].startswith("static"):
                continue
            for cam in "AB":
                t, tr = Sr.res[f"t_{cam}"], Sr.res[f"track_{cam}"]
                lat = Sr.res[f"latency_{cam}_ms"] * 1e3
                t_end = Sr.steps[i + 1][1] if i + 1 < len(Sr.steps) else s[2] + 8e6
                m = (t > s[2] + lat + 100e3) & (t < t_end + lat - 5e3) & (tr[:, 2] >= 0)
                tt = (t[m] - t[m][0]) / 1e6
                uu, vv = tr[m, 2], tr[m, 3]
                du = np.polyfit(tt, uu, 1)[0]
                dv = np.polyfit(tt, vv, 1)[0]
                say(f"  {s[5]:10s} cam {cam}: {m.sum()} frames, sd u {uu.std():.3f} v {vv.std():.3f} px, "
                    f"drift u {du * 60:+.2f} v {dv * 60:+.2f} px/min, mean ({uu.mean():.2f}, {vv.mean():.2f})")
                out["static"][f"{s[5]}_{cam}"] = dict(sd_px=[float(uu.std()), float(vv.std())],
                                                      drift_px_per_min=[float(du * 60), float(dv * 60)],
                                                      mean_px=[float(uu.mean()), float(vv.mean())])

    # ---------------------------------------------------------------- step 3
    if "step3" in runs:
        say("\n== step 3 (re-fit only the offsets from 5 codes), repeated")
        S3 = runs["step3"]
        m = S3.sel("s3")
        idx = np.where(m)[0]
        P3, _ = tri(S3, m)
        offs = []
        for rep in range(len(idx) // 5):
            sl = slice(5 * rep, 5 * rep + 5)
            c3 = gv.refit_offset(cal7, S3.V[m][sl], P3[sl], S3.S[m][sl])
            offs.append(c3.offset)
            if H:
                miss = np.array([c3.miss_mm(*v, p, s) for v, p, s in zip(H.V[hi], Ph, H.S[hi])])
                say(f"  rep {rep}: offsets {np.round(c3.offset, 4)} V (vs step 2: {np.round(1e3 * (c3.offset - cal7.offset), 1)} mV), "
                    f"held-out miss RMS {rms(miss):.2f} mm")
        offs = np.array(offs)
        if len(offs) > 1:
            sd = offs.std(0, ddof=1)
            say(f"  offset spread between repeats: {np.round(1e3 * sd, 2)} mV sd = "
                f"{np.round(1e3 * 2 * np.abs(cal7.gain) * sd, 3)} mrad optical")
            out["step3"] = dict(offsets=offs.tolist(), sd_mV=(1e3 * sd).tolist())

    # ---------------------------------------------------------------- drift over the campaign
    if "grid2" in runs:
        say("\n== drift: grid2 (end of campaign) against grid (start), approach g-- only")
        G2 = runs["grid2"]
        m1 = G.sel("g--")
        m2 = G2.sel("g--")
        k1 = {tuple(v): uv for v, uv in zip(G.V[m1], G.uv[m1])}
        d = np.array([uv - k1[tuple(v)] for v, uv in zip(G2.V[m2], G2.uv[m2]) if tuple(v) in k1])
        say(f"  {len(d)} codes: camera A shift u {d[:, 0].mean():+.3f} v {d[:, 1].mean():+.3f} px (sd {d[:, 0].std():.3f}, {d[:, 1].std():.3f}); "
            f"camera B u {d[:, 2].mean():+.3f} v {d[:, 3].mean():+.3f} px")
        dt = (G2.steps[0][1] - G.steps[0][1]) / 60e6
        out["drift"] = dict(minutes=float(dt), mean_shift_px=d.mean(0).tolist())

    # ---------------------------------------------------------------- range
    if "range" in runs:
        Rr = runs["range"]
        say("\n== full DAC range 0-10 V: spot found in both cameras for "
            f"{int(Rr.ok.sum())}/{len(Rr.ok)} codes")
        for v, ok, uv in zip(Rr.V, Rr.ok, Rr.uv):
            if not ok:
                say(f"  missing at DAC {v}")

    # ---------------------------------------------------------------- laser peak over the campaign
    say("\n== laser brightness (median spot peak per run, camera A / B)")
    for n, r in runs.items():
        say(f"  {n:8s} {np.nanmedian(r.peak[:, 0]):5.0f} / {np.nanmedian(r.peak[:, 1]):5.0f}")

    json.dump(out, open(os.path.join(C, "results.json"), "w"), indent=1, default=float)
    open(os.path.join(C, "summary.txt"), "w").write("\n".join(OUT) + "\n")
    if a.save:
        dst = os.path.join(st.ROOT, "calib", a.save)
        os.makedirs(dst, exist_ok=True)
        # '/' separators also when the fit runs on Windows: the Pis read these paths
        rel = lambda p: os.path.relpath(p, st.ROOT).replace(os.sep, "/")  # noqa: E731
        if a.stereo:                     # checkerboard stereo (stereo_solve.py): kept as it is
            sj = json.load(open(a.stereo))
            sj["laser_epipolar_rms_px"] = rms(e)
            sj["laser_check_source"] = rel(C)
            json.dump(sj, open(f"{dst}/stereo.json", "w"), indent=2)
        else:
            json.dump(dict(pitch_deg=float(np.degrees(S.pitch)), roll_deg=float(np.degrees(S.roll)),
                           yaw_deg=float(np.degrees(S.yaw)), cal_A=rel(S.cal_A), cal_B=rel(S.cal_B),
                           note=("PROVISIONAL: pitch/roll from laser-spot epipolar error, yaw "
                                 + (f"from a measured distance of {a.distance:.0f} mm to the wall at camera A's centre"
                                    if a.distance and not a.stereo else "= CAD")
                                 + ", both cameras use the Pi Zero's intrinsics. Replace with steps 0/1 (checkerboard)."),
                           epipolar_rms_px=rms(e), source=rel(C)), open(f"{dst}/stereo.json", "w"), indent=2)
        json.dump(dict(cal7.to_dict(), model="mirror angle [rad] = gain*(V[chan]-offset) + hyst*s[chan]; "
                       "s = +1/-1 = last move of that channel up/down; optical = 2 x mirror",
                       geometry="CAD (llts_head.scad), mirror gap 10.5 mm, frame = camera A",
                       source=rel(C)), open(f"{dst}/galvo.json", "w"), indent=2)
        json.dump(dict(point=c0.tolist(), normal=nrm.tolist(), frame="camera A, mm"), open(f"{dst}/wall.json", "w"), indent=2)
        say(f"\nsaved calib/{a.save}/stereo.json, galvo.json, wall.json")


if __name__ == "__main__":
    main()
