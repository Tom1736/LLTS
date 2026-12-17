"""Start-of-run recalibration from laser spots that both cameras see.

The cameras and the galvo drift between runs (a camera tilts by a few 0.1 deg, the galvo's
zero moves). At the start of a run the tracker steps the laser over a small grid of DAC codes
(approached from below on both channels), takes the spot in both cameras for each code, and
calls recalibrate(). It refits, together:

  - camera B's pitch and roll (the stereo rotation): fixed by the epipolar condition alone,
    so they need no known distance;
  - the galvo's two offsets (and, with fit_gain, its two gains): the beam must pass through
    the triangulated spot.

Yaw is NOT refitted from the spots: it trades off almost one-for-one against the galvo's
horizontal offset (correlation 0.94-0.97 in the 2026-12-15/16 campaigns, +-0.25..0.9 deg).
It is kept from the stored calibration, or set from a tape measurement (wall_mm: the top
front edge of the front rail, CAD (-82.5, 31, 10), level to the wall plane of the spots).

Every 4th code is held out of the fit and used to check it; the result is accepted only if
the spots fit and the held-out codes agree (see LIMITS). recalibrate() never raises on bad
data: it returns ok=False with the reason.

Offline check against recorded campaigns: python tools/stereo/recal.py --check
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import galvo as gv  # noqa: E402
import stereo  # noqa: E402

def least_squares(fun, x0, f_scale=2.0, iters=60):
    """Robust (soft-L1) Levenberg-Marquardt with a numerical Jacobian: the rig's Pis have no
    SciPy. Same loss as scipy.optimize.least_squares(loss="soft_l1", f_scale=f_scale)."""
    x = np.array(x0, float)

    def cost(r):
        return f_scale ** 2 * np.sum(np.sqrt(1 + (r / f_scale) ** 2) - 1)

    r = fun(x)
    c = cost(r)
    lam = 1e-3
    for _ in range(iters):
        h = 1e-6 * np.maximum(1.0, np.abs(x))
        J = np.stack([(fun(x + np.eye(len(x))[i] * h[i]) - r) / h[i] for i in range(len(x))], 1)
        sw = (1 + (r / f_scale) ** 2) ** -0.25                 # sqrt of the IRLS weight of soft-L1
        A, b = J * sw[:, None], r * sw
        H, g = A.T @ A, A.T @ b
        D = np.diag(np.maximum(np.diag(H), 1e-12))
        c_before = c
        while True:
            dx = np.linalg.solve(H + lam * D, -g)
            r2 = fun(x + dx)
            c2 = cost(r2)
            if c2 < c:
                x, r, c, lam = x + dx, r2, c2, max(lam / 3, 1e-9)
                break
            lam *= 4
            if lam > 1e9:
                return x
        if np.all(np.abs(dx) <= 1e-10 * np.maximum(1.0, np.abs(x))) or c_before - c < 1e-10 * max(c, 1e-12):
            break
    return x


def brentq(f, a, b, xtol=1e-5):
    """Root of f in [a, b] by bisection (f(a), f(b) of opposite sign, else ValueError)."""
    fa, fb = f(a), f(b)
    if fa * fb > 0:
        raise ValueError("no sign change")
    while b - a > xtol:
        m = (a + b) / 2
        fm = f(m)
        if fa * fm <= 0:
            b, fb = m, fm
        else:
            a, fa = m, fm
    return (a + b) / 2


RAIL_EDGE_CAD = (-82.5, 31.0, 10.0)   # top front edge of the front rail, under camera A (tape point)
SIG_EPI_PX = 0.3                       # weight of one epipolar residual (B's pixels)
SIG_BEAM_MRAD = 1.0                    # weight of one beam residual (mrad seen from the galvo)
LIMITS = dict(
    min_spots=12,          # spots used in the fit, after outliers
    epi_med_px=1.0,        # |epipolar| median after the fit, all spots
    hold_med_mrad=4.0,     # held-out codes: beam miss median (good fits: campaigns 1.0-3.1, live start-up 3.5 with fastcam's 640x400 spots)
    hold_max_mrad=10.0,    # held-out codes: beam miss max
    max_turn_deg=2.0,      # largest pitch/roll change against the stored calibration
    max_drift_px=3.0,      # a code measured twice (the centre, at the start and the end of the scan): largest move
)


def _rot_many(axis, n, a):
    """rodrigues(axis, a) @ n for an array of angles a (galvo.rodrigues, one row per angle)."""
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    a = np.asarray(a, float)[:, None]
    return n + np.sin(a) * (K @ n) + (1 - np.cos(a)) * (K @ K @ n)


def _hit_many(o, d, p, n):
    """galvo.hit_plane with one ray (o, d) and one plane normal n per row."""
    return o + d * (((p - o) * n).sum(-1) / (d * n).sum(-1))[:, None]


def _reflect_many(d, n):
    return d - 2 * (d * n).sum(-1)[:, None] * n


def beams(cal, V, Sd):
    """cal.beam(*v, s) for every row of V (Nx2 DAC codes) and Sd (Nx2 approach signs), at once:
    (origins Nx3, directions Nx3). Same model as galvo.Calibration.beam / Galvo.beam."""
    V, Sd = np.asarray(V, float).reshape(-1, 2), np.asarray(Sd, float).reshape(-1, 2)
    t = [cal.gain[k] * (V[:, cal.chan[k]] - cal.offset[k]) + cal.hyst[k] * Sd[:, cal.chan[k]] for k in (0, 1)]
    g = cal.g
    n1 = _rot_many(g.a1, g.n1, t[0])
    n2 = _rot_many(g.a2, g.n2, t[1])
    lo, ld = np.broadcast_to(g.lo, n1.shape), np.broadcast_to(g.ld, n1.shape)
    p1 = _hit_many(lo, ld, g.m1, n1)
    d1 = _reflect_many(ld, n1)
    p2 = _hit_many(p1, d1, g.m2, n2)
    return p2, _reflect_many(d1, n2)


def beam_miss_mrad(cal, V, Sd, P):
    """Perpendicular distance of each point from its beam, in mrad seen from the galvo; also
    the 3 components (for the fit)."""
    o, d = beams(cal, V, Sd)
    d = d / np.linalg.norm(d, axis=1, keepdims=True)
    w = np.asarray(P, float).reshape(-1, 3) - o
    comp = (w - (w * d).sum(-1)[:, None] * d) / np.linalg.norm(w, axis=1, keepdims=True) * 1e3
    return np.linalg.norm(comp, axis=1), comp


class _Spots:
    """The spots' undistorted normalised image points, computed once: the fit only turns camera B
    (the intrinsics don't change), so Stereo.epipolar_px / triangulate need not undistort the same
    pixels again for every residual. Same formulas as stereo.Stereo."""

    def __init__(self, S, UV):
        xa, ya = stereo.undistort(UV[:, 0], UV[:, 1], S.KA, S.dA)
        xb, yb = stereo.undistort(UV[:, 2], UV[:, 3], S.KB, S.dB)
        self.a = np.stack([xa, ya, np.ones_like(xa)], -1)
        self.b = np.stack([xb, yb, np.ones_like(xb)], -1)
        self.dA = self.a / np.linalg.norm(self.a, axis=-1, keepdims=True)

    def sub(self, keep):
        s = _Spots.__new__(_Spots)
        s.a, s.b, s.dA = self.a[keep], self.b[keep], self.dA[keep]
        return s

    def epipolar_px(self, S):
        line = self.a @ S.E
        return (line * self.b).sum(-1) / np.hypot(line[..., 0], line[..., 1]) * S.KB[1, 1]

    def triangulate(self, S):
        dA = self.dA
        dB = self.b @ S.R.T
        dB = dB / np.linalg.norm(dB, axis=-1, keepdims=True)
        w = -S.t
        b = (dA * dB).sum(-1)
        d, e = dA @ w, dB @ w
        den = 1 - b * b
        s = (b * e - d) / den
        u = (e - b * d) / den
        p1 = s[..., None] * dA
        p2 = S.t + u[..., None] * dB
        return (p1 + p2) / 2, np.linalg.norm(p1 - p2, axis=-1)


def _mk(S0, pitch, yaw, roll):
    S = stereo.Stereo.__new__(stereo.Stereo)
    S.KA, S.dA, S.KB, S.dB, S.cal_A, S.cal_B = S0.KA, S0.dA, S0.KB, S0.dB, S0.cal_A, S0.cal_B
    S.set_rotation(pitch, yaw, roll)
    return S


def _cal(cal0, off, gain=None):
    c = gv.Calibration.from_dict(cal0.to_dict())
    c.offset = np.array(off, float)
    if gain is not None:
        c.gain = np.array(gain, float)
    return c


def _fit(S0, cal0, V, Sd, UV, yaw, fit_gain, keep, pts=None):
    """Least squares over pitch, roll, offsets (+ gains) with yaw fixed. Returns (S, cal).
    pts: _Spots of all of UV (else made here)."""
    pts = (pts or _Spots(S0, UV)).sub(keep)
    V, Sd = V[keep], Sd[keep]

    def unpack(p):
        S = _mk(S0, p[0], yaw, p[1])
        cal = _cal(cal0, p[2:4], p[4:6] if fit_gain else None)
        return S, cal

    def res(p):
        S, cal = unpack(p)
        e = pts.epipolar_px(S) / SIG_EPI_PX
        P, _ = pts.triangulate(S)
        _, comp = beam_miss_mrad(cal, V, Sd, P)
        return np.r_[e, comp.ravel() / SIG_BEAM_MRAD]

    p0 = [S0.pitch, S0.roll] + list(cal0.offset) + (list(cal0.gain) if fit_gain else [])
    S, cal = unpack(least_squares(res, p0, f_scale=2.0))
    return S, cal


def _wall(P):
    """Robust plane through the spots (drops spots off it, e.g. on the table). (centre, normal, keep)."""
    keep = np.ones(len(P), bool)
    for _ in range(5):
        c = np.median(P[keep], 0)
        n = np.linalg.svd(P[keep] - c)[2][2]
        n = n if n @ c > 0 else -n
        r = (P - c) @ n
        mad = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        keep = np.abs(r - np.median(r[keep])) < 4 * mad + 1.0
    return c, n, keep


def recalibrate(V, Sd, UV, S0, cal0, wall_mm=None, fit_gain=True, hold_every=4, limits=None):
    """V: Nx2 DAC codes (ch0, ch1), Sd: Nx2 approach signs, UV: Nx4 (uA, vA, uB, vB) in the
    calibration's 1280x800 pixels (camera A = Pi 3B, B = Pi 4B), one row per measured code
    (median spot). A code may appear more than once (e.g. the centre at the start and the end
    of the scan): its spots must agree within max_drift_px (else the beam or a camera moved
    during the scan), and they are averaged.
    S0: stereo.Stereo, cal0: galvo.Calibration (the stored ones). fit_gain: refit the galvo's
    two gains too (needed: 2026-12-16 the hold-out spots missed by 5.2-5.8 mm with only the
    offsets refitted, 2.0-2.3 mm with the gains as well).
    Returns dict(ok, S, cal, rows, metrics); S/cal are the new ones (or None if not ok)."""
    L = dict(LIMITS, **(limits or {}))
    V, Sd, UV = (np.asarray(x, float) for x in (V, Sd, UV))
    rows = []
    drift = 0.0
    if len(V):
        key = [tuple(np.round(v, 3)) + tuple(s) for v, s in zip(V, Sd)]
        groups = {}
        for i, k in enumerate(key):
            groups.setdefault(k, []).append(i)
        for idx in groups.values():
            if len(idx) > 1:
                u = UV[idx]
                drift = max(drift, float(np.max(np.hypot(u[:, [0, 2]] - u[0, [0, 2]], u[:, [1, 3]] - u[0, [1, 3]]))))
        first = [idx[0] for idx in groups.values()]
        UV = np.array([np.mean(UV[idx], 0) for idx in groups.values()])
        V, Sd = V[first], Sd[first]
    if drift > L["max_drift_px"]:
        return dict(ok=False, S=None, cal=None, metrics={}, rows=[
            f"recal REJECTED: a code measured twice moved by {drift:.1f} px during the scan (limit {L['max_drift_px']:g}): "
            f"the beam drifted (laser/galvo warming up?) or a camera moved"])
    n = len(V)
    if n < L["min_spots"] + 2:
        return dict(ok=False, S=None, cal=None, rows=[f"recal: only {n} codes seen in both cameras"], metrics={})
    hold = np.zeros(n, bool)
    hold[hold_every // 2::hold_every] = True if hold_every else False
    train = ~hold

    pts = _Spots(S0, UV)
    e0 = pts.epipolar_px(S0)
    P0, _ = pts.triangulate(S0)
    m0, _ = beam_miss_mrad(cal0, V, Sd, P0)
    rows.append(f"recal: {n} codes; stored calibration: epipolar median {np.median(np.abs(e0)):.2f} px "
                f"(signed {np.median(e0):+.2f}), beam miss median {np.median(m0):.2f} mrad")

    def solve(yaw, keep):
        S, cal = _fit(S0, cal0, V, Sd, UV, yaw, fit_gain, keep & train, pts)
        e = pts.epipolar_px(S)
        P, _ = pts.triangulate(S)
        m, _ = beam_miss_mrad(cal, V, Sd, P)
        return S, cal, e, P, m

    def solve_robust(yaw):
        keep = np.abs(e0 - np.median(e0)) < 6.0          # grossly mispaired spots out first
        for _ in range(2):
            S, cal, e, P, m = solve(yaw, keep)
            ee = np.abs(e - np.median(e[keep]))
            lim_e = max(1.5, 4 * 1.4826 * np.median(ee[keep]))
            lim_m = max(1.5, 4 * 1.4826 * np.median(m[keep & train]) + 0.5)
            keep = (ee < lim_e) & (m < lim_m)
        return solve(yaw, keep) + (keep,)

    yaw = S0.yaw
    if wall_mm is not None:
        # the wall's distance is nearly linear in yaw: a few secant steps, each one fit with the
        # spots of the first robust fit (the Pi 4B takes seconds per fit, and nothing reads the
        # cameras meanwhile)
        edge = np.ravel(stereo.cad_to_A(list(RAIL_EDGE_CAD)))
        keep0 = solve_robust(yaw)[-1]

        def edge_dist(y):
            P = solve(y, keep0)[3]
            c, nrm, _ = _wall(P[keep0])
            return float((c - edge) @ nrm) - wall_mm
        y0, y1 = S0.yaw, S0.yaw + np.radians(0.3)
        f0, f1 = edge_dist(y0), edge_dist(y1)
        for _ in range(8):
            if abs(f1) < 0.2 or f1 == f0:
                break
            y0, f0, y1 = y1, f1, y1 - f1 * (y1 - y0) / (f1 - f0)
            f1 = edge_dist(y1)
        if abs(f1) > 2.0 or abs(y1 - S0.yaw) > np.radians(3):
            return dict(ok=False, S=None, cal=None, metrics={},
                        rows=rows + [f"recal: no yaw within +-3 deg of the stored one puts the wall at {wall_mm:g} mm"])
        yaw = y1
    S, cal, e, P, m, keep = solve_robust(yaw)

    used = keep & train
    hk = keep & hold
    met = dict(n=n, drift_px=drift, used=int(used.sum()), held=int(hk.sum()), dropped=int((~keep).sum()),
               epi_med=float(np.median(np.abs(e[keep]))), epi_med_before=float(np.median(np.abs(e0))),
               fit_med_mrad=float(np.median(m[used])), hold_med_mrad=float(np.median(m[hk])) if hk.any() else np.nan,
               hold_max_mrad=float(np.max(m[hk])) if hk.any() else np.nan,
               d_pitch_deg=float(np.degrees(S.pitch - S0.pitch)), d_roll_deg=float(np.degrees(S.roll - S0.roll)),
               d_yaw_deg=float(np.degrees(S.yaw - S0.yaw)),
               pitch_deg=float(np.degrees(S.pitch)), roll_deg=float(np.degrees(S.roll)), yaw_deg=float(np.degrees(S.yaw)),
               offset=[float(x) for x in cal.offset], d_offset=[float(a - b) for a, b in zip(cal.offset, cal0.offset)],
               gain=[float(x) for x in cal.gain], z_med_mm=float(np.median(P[keep][:, 2])))
    c, nrm, _ = _wall(P[keep])
    met["rail_edge_to_wall_mm"] = float((c - np.ravel(stereo.cad_to_A(list(RAIL_EDGE_CAD)))) @ nrm)
    rows.append(f"recal: camera B pitch {met['pitch_deg']:.3f} ({met['d_pitch_deg']:+.3f}) roll {met['roll_deg']:.3f} "
                f"({met['d_roll_deg']:+.3f}) yaw {met['yaw_deg']:.3f} deg ({'from the tape' if wall_mm is not None else 'kept'}); "
                f"galvo offsets {cal.offset[0]:.4f} {cal.offset[1]:.4f} V ({met['d_offset'][0]:+.4f} {met['d_offset'][1]:+.4f})"
                + (f", gains {cal.gain[0]:.5f} {cal.gain[1]:.5f}" if fit_gain else ""))
    rows.append(f"recal: {met['used']} spots fitted, {met['held']} held out, {met['dropped']} dropped, repeat drift "
                f"{drift:.1f} px; epipolar median "
                f"{met['epi_med']:.2f} px; beam miss median {met['fit_med_mrad']:.2f} mrad (fitted), held out "
                f"{met['hold_med_mrad']:.2f} / max {met['hold_max_mrad']:.2f} mrad; spots at {met['z_med_mm']:.0f} mm, "
                f"wall {met['rail_edge_to_wall_mm']:.0f} mm from the rail edge")
    bad = []
    if met["used"] < L["min_spots"]:
        bad.append(f"only {met['used']} spots usable (need {L['min_spots']})")
    if met["epi_med"] > L["epi_med_px"]:
        bad.append(f"epipolar median {met['epi_med']:.2f} px > {L['epi_med_px']}")
    if not met["held"]:
        bad.append("no held-out code left to check the fit")
    elif met["hold_med_mrad"] > L["hold_med_mrad"] or met["hold_max_mrad"] > L["hold_max_mrad"]:
        bad.append(f"held-out codes miss by {met['hold_med_mrad']:.2f} / max {met['hold_max_mrad']:.2f} mrad "
                   f"(limit {L['hold_med_mrad']} / {L['hold_max_mrad']})")
    if max(abs(met["d_pitch_deg"]), abs(met["d_roll_deg"])) > L["max_turn_deg"]:
        bad.append(f"camera B turned by more than {L['max_turn_deg']} deg: redo the stereo calibration")
    if bad:
        return dict(ok=False, S=None, cal=None, S_fit=S, cal_fit=cal, metrics=met,
                    rows=rows + ["recal REJECTED: " + "; ".join(bad)])
    return dict(ok=True, S=S, cal=cal, S_fit=S, cal_fit=cal, metrics=met, rows=rows + ["recal accepted"])


def stereo_dict(S, base, note):
    """stereo.json contents for S, paths and fields like the stored file base (a dict)."""
    d = dict(base)
    d.update(pitch_deg=float(np.degrees(S.pitch)), yaw_deg=float(np.degrees(S.yaw)), roll_deg=float(np.degrees(S.roll)),
             note=note)
    return d


# ---------------------------------------------------------------- offline check on campaigns

def grid_codes(n=7, span=3.0, c=5.0):
    """n x n codes at c +- span V, snake order (short moves), with the centre measured again
    at the start and the end (drift check)."""
    g = np.linspace(c - span, c + span, n)
    out = []
    for j, b in enumerate(g):
        out += [(float(a), float(b)) for a in (g if j % 2 == 0 else g[::-1])]
    return [(c, c)] + out + [(c, c)]


def score(S, cal, R):
    """Beam miss of a campaign run's spots (all approach states) under S/cal: (median mm, p90 mm, median mrad)."""
    P, _ = S.triangulate(*R.uv[R.ok].T)
    m, _ = beam_miss_mrad(cal, R.V[R.ok], R.S[R.ok], P)
    mm = m * np.linalg.norm(P - np.ravel(cal.beam(5, 5)[0]), axis=1) / 1e3
    return float(np.median(mm)), float(np.percentile(mm, 90)), float(np.median(m))


def main():
    import argparse
    import analyse_campaign as ac
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="run on recorded campaigns (see --runs)")
    ap.add_argument("--calib", default="calib/galvo-2026-12-15d-fast", help="stored calibration to start from")
    ap.add_argument("--runs", default="recordings/calib-2026-12-15-fast,recordings/calib-2026-12-16-fast")
    ap.add_argument("--grids", default="7x3,5x2,5x4", help="start-up grids to try: NxSPAN (N codes per axis, 5 +- SPAN V)")
    ap.add_argument("--tags", default="g--,g++", help="grid passes to take the spots from, one at a time (the tag is the "
                    "pre-step offset: g-- is approached from below on both channels, as at start-up)")
    ap.add_argument("--wall-mm", type=float)
    ap.add_argument("--gain", default="1,0", help="fit the galvo gains too: 0, 1 or 0,1 (both)")
    ap.add_argument("-v", action="store_true", help="print each fit's report")
    a = ap.parse_args()
    root = os.path.normpath(os.path.join(HERE, "..", ".."))
    S0 = stereo.Stereo.from_json(os.path.join(root, a.calib, "stereo.json"))
    cal0 = gv.Calibration.from_dict(json.load(open(os.path.join(root, a.calib, "galvo.json"))))
    for run in a.runs.split(","):
        G = ac.Run(os.path.join(root, run, "grid"))
        H = ac.Run(os.path.join(root, run, "holdout"))
        st = score(S0, cal0, H)
        print(f"== {run}: hold-out run {int(H.ok.sum())} spots; stored calibration misses them by median {st[0]:.1f} mm "
              f"(90% {st[1]:.1f}), {st[2]:.2f} mrad")
        print("   grid   pass gain codes  ok   dpitch  droll   fit/held mrad   hold-out run: median mm  90% mm  mrad")
        for g in a.grids.split(","):
            n, span = int(g.split("x")[0]), float(g.split("x")[1])
            for tag in a.tags.split(","):
                V, Sd, UV = _spots(G, grid_codes(n, span), [tag])
                for fg in (int(x) for x in a.gain.split(",")):
                    r = recalibrate(V, Sd, UV, S0, cal0, wall_mm=a.wall_mm, fit_gain=bool(fg))
                    met = r["metrics"]
                    if not met:
                        print(f"  {g:>5} {tag:>5} {fg:4d} {len(V):5d}  --  " + r["rows"][-1])
                        continue
                    sc = score(r["S_fit"], r["cal_fit"], H)
                    print(f"  {g:>5} {tag:>5} {fg:4d} {len(V):5d} {'yes' if r['ok'] else 'NO ':>3}  {met['d_pitch_deg']:+.3f} "
                          f"{met['d_roll_deg']:+.3f}   {met['fit_med_mrad']:5.2f} / {met['hold_med_mrad']:5.2f}"
                          f"   {sc[0]:21.1f} {sc[1]:7.1f} {sc[2]:5.2f}")
                    if a.v:
                        for row in r["rows"]:
                            print("        " + row)


def _spots(R, codes, tags):
    m = R.ok & np.isin(R.tag, list(tags))
    V, S, UV = R.V[m], R.S[m], R.uv[m]
    out = []
    for c in codes:
        d = np.hypot(*(V - c).T)
        if not len(d) or d.min() > 0.3:
            continue
        k = d <= d.min() + 1e-9
        out.append((V[k][0], S[k][0], np.median(UV[k], 0)))
    if not out:
        return np.zeros((0, 2)), np.zeros((0, 2)), np.zeros((0, 4))
    return tuple(np.array(x) for x in zip(*out))


if __name__ == "__main__":
    main()
