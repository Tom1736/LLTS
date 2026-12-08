"""Fusion core of the dual-rate pipeline (plan.md): no hardware, so it runs in tests (sim_dual.py)
and on the Pi 4B inside follow3d_dual.py.

Cameras:
  A  slowcam.c on the Pi 3B: 1280x800 (calibration pixels), 10 ms exposure, 50 fps, whole frames.
  B  fastcam.c on the Pi 4B: bands of the 640x400 mode at 400 fps (u_full = 2 u + 0.5).
Both send aimcam_crop-style frame lines (parse_dual).

Time: everything is on the Pi 4B's CLOCK_MONOTONIC in us, in camera B's convention (a frame's
  V4L2 timestamp), which is also the time base of the galvo delay test. Camera A's frames are put on
  this clock through the shared 10 Hz reference pulse: both cameras print since_us = frame
  timestamp - its reference edge, and B's frames give that edge's time on this clock (ClockMap):
      t_A = edge_B + since_A + a_offset_us - (expo_A - expo_B) / 2
  a_offset_us (-160 by default) is the optical offset between the two Pis that sync_check.py
  measured (camera B's exposure 160 us after camera A's at the same label). The exposure term
  assumes the OV9281 ends its global-shutter exposure at a fixed point before the frame
  timestamp, so a frame's middle of exposure is expo / 2 before it; to be checked optically
  (sync_check.py with different exposures), adjust a_offset_us if needed.

Filter (EKF): position, speed and acceleration in 3D (camera A's frame, mm), white-jerk process
  noise q (as follow3d_crop's CA3, now coupled). Each camera's blob is its own measurement, the
  view ray in normalised undistorted coordinates, at that frame's own time. So the 400 fps camera
  updates the filter every 2.5 ms (sideways precise, depth only through the motion model), and each
  50 fps frame fixes the depth. A measurement older than the filter's time (camera A's lines come
  ~8 ms after their exposure) is handled by going back to the saved state before it and applying
  the later measurements again (EKF.add).

Modes:
  TRACK    both cameras search small windows around the prediction. Camera A gets "pred u v hu hv"
           for its next frame (the filter projected into A: a second-order Taylor step of the
           state), camera B follows with its own filter and gets hints when it follows the wrong
           blob. Every frame is one search run of its camera; lost_runs runs in a row of either
           camera without an accepted blob: ACQUIRE. Counted per camera, so camera A failing alone
           (5 frames, 100 ms without a depth fix, e.g. after a wrong start) also counts, while
           camera B (5 frames = 12.5 ms) drops the object fastest.
  ACQUIRE  camera B idles ("idle"), camera A searches whole frames ("acq"). A blob there is a
           candidate: camera B gets its view ray as a line ("line ..."), puts its band on it and
           follows the blob nearest to it (CONFIRM).
  CONFIRM  a camera B blob whose ray meets the candidate's (gap, depth), at the same 3D point in
           confirm_frames camera B frames in a row, starts the filter (TRACK). Nothing within
           confirm_us: that candidate is rejected for a while, ACQUIRE.
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
from stereo_pair import parse_line  # noqa: E402
import stereo  # noqa: E402,F401  (sim_dual.py uses dc.stereo)

EXTRA = ("y0", "h", "gain", "trk", "tu", "tv", "tr", "unc", "miss", "since", "wx0", "wy0", "wx1", "wy1",
         "grow", "cmode", "drops", "expo")
EXTRA_T = (int, int, float, int, float, float, float, int, int, float, int, int, int, int, int, int, int, float)
EXTRA_D = (0, 0, 1.0, 0, -1.0, -1.0, 0.0, 0, 0, -1.0, 0, 0, 0, 0, 0, 0, 0, 0.0)
MATCH_EDGE_US = 50_000       # A's and B's edges are the same edge if their realtimes are this close
TRACK, ACQUIRE, CONFIRM = "track", "acquire", "confirm"


def parse_dual(line):
    """A slowcam / fastcam frame line: parse_line's dict plus EXTRA, or None."""
    fr = parse_line(line)
    if fr is None:
        return None
    f = line.split()
    try:
        k = int(f[14])
        e = f[15 + 3 * k:15 + 3 * k + len(EXTRA)]
        if len(e) == len(EXTRA):
            for name, conv, v in zip(EXTRA, EXTRA_T, e):
                fr[name] = conv(float(v)) if conv is int else conv(v)
    except (ValueError, IndexError):
        pass
    for name, d in zip(EXTRA, EXTRA_D):
        fr.setdefault(name, d)
    fr["raw"] = line.strip()
    return fr


def undistort_full(u, v, K, dist, iters=10):
    """Calibration pixels (1280x800) -> normalised undistorted (x, y); stereo.undistort in floats."""
    k1, k2, p1, p2, k3 = (float(c) for c in dist)
    xd, yd = (u - float(K[0, 2])) / float(K[0, 0]), (v - float(K[1, 2])) / float(K[1, 1])
    x, y = xd, yd
    for _ in range(iters):
        r2 = x * x + y * y
        rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        x = (xd - (2 * p1 * x * y + p2 * (r2 + 2 * x * x))) / rad
        y = (yd - (p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)) / rad
    return x, y


class ClockMap:
    """Camera A's frame times on this Pi's clock, through the reference edges both cameras see."""

    def __init__(self, a_offset_us=-160.0):
        self.edges = {}              # B's edge realtime (us) -> the edge on this clock (us)
        self.a_offset_us = a_offset_us

    def add_b(self, fr):
        if fr["locked"] and fr["since"] >= 0 and fr["edge"] > 0:
            self.edges[fr["edge"]] = fr["ts"] - fr["since"]
            if len(self.edges) > 40:
                for k in sorted(self.edges)[:-20]:
                    del self.edges[k]

    def frame_time(self, fr):
        """Camera A frame's timestamp on this clock (B's convention), or None."""
        if not fr["locked"] or fr["since"] < 0 or fr["edge"] <= 0:
            return None
        best = None
        for e, mono in self.edges.items():
            d = abs(e - fr["edge"])
            if d < MATCH_EDGE_US and (best is None or d < best[0]):
                best = (d, mono)
        return None if best is None else best[1] + fr["since"] + self.a_offset_us


class EKF:
    """Constant-acceleration EKF in 3D with view-ray measurements at their own times.
    State [p(3), v(3), a(3)] in mm, mm/s, mm/s^2; time in us. q: white-jerk PSD, mm^2/s^5."""

    HIST_US = 80_000

    def __init__(self, q):
        self.q = q
        self.n = 0
        self.t = None
        self.hist = []               # (t, h, z, R, x after, P after), in time order
        self.base = None             # (t, x, P) before hist[0]
        self._fq = {}                # dt in us -> (F, Q): the frames come at a few fixed intervals
        self._memo = None            # the last state_at: (source x, source t, t, x, P)

    def reset(self, t, p, sp=30.0, sz=None, sv=3000.0, sa=3e4):
        self.t = t
        self.x = np.zeros(9)
        self.x[:3] = p
        sz = sp if sz is None else sz
        self.P = np.diag([sp * sp, sp * sp, sz * sz] + [sv * sv] * 3 + [sa * sa] * 3)
        self.n = 1
        self.hist = []
        self.base = (t, self.x.copy(), self.P.copy())

    def _FQ(self, dt_us):
        key = int(round(dt_us))
        fq = self._fq.get(key)
        if fq is None:
            dt = key / 1e6
            d2, d3, d4, d5 = dt ** 2, dt ** 3, dt ** 4, dt ** 5
            M = ((1, dt, d2 / 2), (0, 1, dt), (0, 0, 1))
            Qm = ((d5 / 20, d4 / 8, d3 / 6), (d4 / 8, d3 / 3, d2 / 2), (d3 / 6, d2 / 2, dt))
            F, Q = np.zeros((9, 9)), np.zeros((9, 9))
            for i in range(3):
                for j in range(3):
                    for k in range(3):
                        F[3 * i + k, 3 * j + k] = M[i][j]
                        Q[3 * i + k, 3 * j + k] = self.q * Qm[i][j]
            if len(self._fq) > 512:
                self._fq.clear()
            fq = self._fq[key] = (F, Q)
        return fq

    def _pred(self, x, P, dt_us):
        if dt_us <= 0:
            return x, P
        F, Q = self._FQ(dt_us)
        return F @ x, F @ P @ F.T + Q

    def state_at(self, t):
        """(x, P) at time t from the saved state at or before t; None if t is before the history."""
        if self.n == 0:
            return None
        src = None
        if t >= self.t:
            src = (self.t, self.x, self.P)
        else:
            for e in reversed(self.hist):
                if e[0] <= t:
                    src = (e[0], e[4], e[5])
                    break
            if src is None:
                if self.base[0] <= t:
                    src = self.base
                else:
                    return None
        m = self._memo
        if m is not None and m[0] is src[1] and m[1] == src[0] and m[2] == t:
            return m[3], m[4]
        x, P = self._pred(src[1], src[2], t - src[0])
        self._memo = (src[1], src[0], t, x, P)
        return x, P

    def reanchor(self, t, p, sp, sz, sv=1500.0):
        """Replace the position at time t (older than or at the filter's time) by p, with fresh
        position errors (sp sideways, sz in depth); speed and acceleration scaled by the change of
        depth (camera B's rays give angles: at the wrong depth every speed is off by that factor);
        then apply the later measurements again."""
        st = self.state_at(t)
        if st is None:
            return False
        x, _ = st
        k = p[2] / x[2] if x[2] > 0 else 1.0
        later = [e[:4] for e in self.hist if e[0] > t]
        later_n = self.n
        x = np.concatenate([np.asarray(p, float), x[3:] * k])
        self.reset(t, x[:3], sp=sp, sz=sz, sv=sv)
        self.x = x
        self.base = (t, self.x.copy(), self.P.copy())
        for tm, hm, zm, Rm in later:
            self.add(tm, hm, zm, Rm)
        self.n = later_n + 1
        return True

    def at(self, t):
        """Position and speed at t (extrapolated from the newest state)."""
        dt = (t - self.t) / 1e6
        x = self.x
        return x[:3] + x[3:6] * dt + x[6:] * dt * dt / 2, x[3:6] + x[6:] * dt

    @staticmethod
    def innovation(x, P, h, z, R):
        """h(p) -> (z_pred, H 2x3); returns (y, S, H9)."""
        zp, H3 = h(x[:3])
        H = np.zeros((2, 9))
        H[:, :3] = H3
        y = np.asarray(z, float) - zp
        S = H @ P @ H.T + R
        return y, S, H

    @staticmethod
    def _inv2(S):
        a, b, c, d = S[0, 0], S[0, 1], S[1, 0], S[1, 1]
        det = a * d - b * c
        return np.array([[d, -b], [-c, a]]) / det

    def nis(self, t, h, z, R):
        st = self.state_at(t)
        if st is None:
            return math.inf, None
        y, S, _ = self.innovation(st[0], st[1], h, z, R)
        return float(y @ self._inv2(S) @ y), y

    def _apply(self, x, P, h, z, R):
        y, S, H = self.innovation(x, P, h, z, R)
        PHt = P @ H.T
        K = PHt @ self._inv2(S)
        x = x + K @ y
        P = P - K @ PHt.T
        return x, (P + P.T) / 2

    def add(self, t, h, z, R):
        """Measurement z = h(p) + noise(R) at time t. Returns False if it is older than the history."""
        if self.n == 0:
            return False
        if t >= self.t:
            x, P = self.state_at(t)                  # usually the prediction nis() just made
            self.x, self.P = self._apply(x, P, h, z, R)
            self.t = t
            self.hist.append((t, h, z, R, self.x.copy(), self.P.copy()))
        else:
            i = len(self.hist)
            while i > 0 and self.hist[i - 1][0] > t:
                i -= 1
            st = (self.hist[i - 1][0], self.hist[i - 1][4], self.hist[i - 1][5]) if i else self.base
            if st[0] > t:
                return False
            later = self.hist[i:]
            del self.hist[i:]
            tt, x, P = st
            for (tm, hm, zm, Rm) in [(t, h, z, R)] + [e[:4] for e in later]:
                x, P = self._pred(x, P, tm - tt)
                x, P = self._apply(x, P, hm, zm, Rm)
                tt = tm
                self.hist.append((tm, hm, zm, Rm, x.copy(), P.copy()))
            self.t, self.x, self.P = tt, x, P
        self.n += 1
        while self.hist and self.hist[0][0] < self.t - self.HIST_US:
            e = self.hist.pop(0)
            self.base = (e[0], e[4], e[5])
        return True


class Fusion:
    """Mode machine + filter. on_a / on_b take parsed frame lines (B's on this clock already) and
    return commands [(cam, message)]; aim_point gives where to aim."""

    def __init__(self, S, q=1e10, a_px=1.5, b_px=1.0, lost_runs=5, gate_nis=16.0, a_offset_us=-160.0,
                 depth=(200.0, 6000.0), init_gap=40.0, confirm_us=50_000, a_period_us=20_000.0,
                 b_period_us=2_500.0, margin_a=20.0, hint_us=20_000, reject_us=1_000_000, confirm_frames=2):
        self.S = S
        self.ekf = EKF(q)
        self.clock = ClockMap(a_offset_us)
        self.lost_runs, self.gate, self.depth, self.init_gap = lost_runs, gate_nis, depth, init_gap
        self.confirm_us, self.a_period, self.b_period, self.margin_a = confirm_us, a_period_us, b_period_us, margin_a
        self.hint_us, self.reject_us, self.confirm_frames = hint_us, reject_us, confirm_frames
        self.cand_hits = []          # CONFIRM: (t, P) of camera B frames that agreed
        fA, fB = float(S.KA[1, 1]), float(S.KB[1, 1])
        self.RA = np.eye(2) * (a_px / fA) ** 2
        self.RB = np.eye(2) * (2 * b_px / fB) ** 2          # b_px in 640x400 px
        self.Rt = np.asarray(S.R, float).T                    # B from A: Q = Rt (P - t)
        self.tvec = np.asarray(S.t, float).reshape(3)
        self.mode = ACQUIRE
        self.runs_missed = {"A": 0, "B": 0}
        self.cand = None             # CONFIRM: (uA, vA, t_A, t_until)
        self.rejected = []           # (uA, vA, until)
        self.last_hint = {"A": -1e18, "B": -1e18}
        self.t_meas = None           # last accepted measurement (us)
        self.n_A = self.n_B = 0      # accepted measurements since the filter started
        self.t_a_used = None         # camera A's last accepted measurement (us): the depth's age
        self.expo_A = 10000.0
        self.expo_B = 1000.0
        self.last_b = None
        self.last_a_t = None         # camera A's last frame timestamp on this clock
        self.last_a_r = 15.0         # its object radius, px
        self.row = {}
        self.stats = dict(acq=0, confirm_ok=0, confirm_fail=0, lost=0, a_used=0, b_used=0, a_frames=0, b_frames=0,
                          a_unmapped=0, a_old=0, a_gated=0, b_gated=0)

    # ---- camera models (normalised, undistorted coordinates)
    @staticmethod
    def _hA(p):
        x, y, z = p
        return np.array([x / z, y / z]), np.array([[1 / z, 0, -x / z / z], [0, 1 / z, -y / z / z]])

    def _hB(self, p):
        Q = self.Rt @ (p - self.tvec)
        x, y, z = Q
        J = np.array([[1 / z, 0, -x / z / z], [0, 1 / z, -y / z / z]]) @ self.Rt
        return np.array([x / z, y / z]), J

    def zA(self, u, v):
        return undistort_full(u, v, self.S.KA, self.S.dA)

    def zB(self, u6, v6):
        return undistort_full(2 * u6 + 0.5, 2 * v6 + 0.5, self.S.KB, self.S.dB)

    def t_of_a(self, fr):
        t = self.clock.frame_time(fr)
        if t is None:
            return None
        self.expo_A = fr["expo"] or self.expo_A
        return t - (self.expo_A - self.expo_B) / 2

    # ---- geometry helpers
    def project(self, P):
        """3D point -> (uA, vA) 1280x800 and (uB, vB) 640x400."""
        uA, vA, uB, vB = self.S.project(np.asarray(P, float))
        return (float(uA[0]), float(vA[0])), ((float(uB[0]) - 0.5) / 2, (float(vB[0]) - 0.5) / 2)

    def ray_in_b(self, uA, vA):
        """Camera A pixel's view ray over the depth range as a segment in camera B (640x400)."""
        x, y = self.zA(uA, vA)
        d = np.array([x, y, 1.0])
        z0, z1 = max(self.depth[0], 300.0), self.depth[1]
        uA_, vA_, uB, vB = self.S.project(np.array([d * z0, d * z1]))
        return ((uB[0] - 0.5) / 2, (vB[0] - 0.5) / 2, (uB[1] - 0.5) / 2, (vB[1] - 0.5) / 2)

    def triangulate(self, za, zb):
        """Normalised A and B coordinates -> (P, gap mm)."""
        a = np.array([za[0], za[1], 1.0])
        a /= np.linalg.norm(a)
        b = np.asarray(self.S.R, float) @ np.array([zb[0], zb[1], 1.0])
        b /= np.linalg.norm(b)
        w = -self.tvec
        bb = a @ b
        d, e = a @ w, b @ w
        den = 1 - bb * bb
        s, u = (bb * e - d) / den, (e - bb * d) / den
        p1, p2 = s * a, self.tvec + u * b
        return (p1 + p2) / 2, float(np.linalg.norm(p1 - p2))

    # ---- modes
    def _to_acquire(self, out, why):
        if self.mode != ACQUIRE:
            self.stats["lost" if self.mode == TRACK else "confirm_fail"] += 1
        self.mode = ACQUIRE
        self.cand = None
        self.ekf.n = 0
        self.runs_missed = {"A": 0, "B": 0}
        self.row["event"] = why
        out += [("A", "acq"), ("B", "idle")]

    def _run(self, cam, ok, out):
        """One search run (a frame of camera cam) in TRACK."""
        if ok:
            self.runs_missed[cam] = 0
            return
        self.runs_missed[cam] += 1
        if self.runs_missed[cam] >= self.lost_runs:
            self._to_acquire(out, f"lost: {self.lost_runs} runs of camera {cam} without the object")

    def _pick(self, t, h, R, zs):
        """The candidate with the smallest NIS at time t: (index, nis) or (None, inf)."""
        best = (None, math.inf)
        for i, z in enumerate(zs):
            n, _ = self.ekf.nis(t, h, z, R)
            if n < best[1]:
                best = (i, n)
        return best

    def on_b(self, fr, now):
        """A camera B frame (this Pi). Returns commands."""
        out = []
        self.stats["b_frames"] += 1
        self.clock.add_b(fr)
        self.expo_B = fr["expo"] or self.expo_B
        self.last_b = fr
        t = fr["ts"]
        cands = [(u, v) for u, v, _ in fr["cands"]]
        self.row = dict(cam="B", t=t, n=len(cands), uv=None, nis=math.nan, used=0)
        if self.mode == TRACK and self.ekf.n:
            zs = [self.zB(u, v) for u, v in cands]
            i, n = self._pick(t, self._hB, self.RB, zs) if zs else (None, math.inf)
            ok = i is not None and n < self.gate
            self.row.update(uv=cands[i] if i is not None else None, nis=n)
            if ok and self.ekf.add(t, self._hB, zs[i], self.RB):
                self.row["used"] = 1
                self.stats["b_used"] += 1
                self.n_B += 1
                self.t_meas = max(self.t_meas or t, t)
                # camera B should follow this blob
                u, v = cands[i]
                r = max(fr["tr"], 6.0)
                if (fr["trk"] == 0 or math.hypot(fr["tu"] - u, fr["tv"] - v) > max(12.0, 2 * r)) and now - self.last_hint["B"] >= self.hint_us:
                    self.last_hint["B"] = now
                    out.append(("B", f"hint {u:.1f} {v:.1f} {r:.1f}"))
            elif i is not None:
                self.stats["b_gated"] += 1
            self._run("B", ok, out)
            # lost in camera B but the filter still knows: show it where
            if not ok and self.mode == TRACK and now - self.last_hint["B"] >= self.hint_us:
                P, _ = self.ekf.at(t + self.b_period)
                if self.depth[0] <= P[2] <= self.depth[1]:
                    _, (u, v) = self.project(P)
                    self.last_hint["B"] = now
                    out.append(("B", f"hint {u:.1f} {v:.1f} 12.0"))
        elif self.mode == CONFIRM:
            uA, vA, tA, until = self.cand
            za = self.zA(uA, vA)
            best = None
            for u, v in cands:
                P, gap = self.triangulate(za, self.zB(u, v))
                scale = max(1.0, P[2] / 1000.0)
                if self.depth[0] <= P[2] <= self.depth[1] and gap < self.init_gap * scale and (best is None or gap < best[1]):
                    best = (P, gap, (u, v))
            if best is not None:
                P, gap, (u, v) = best
                # the same 3D point (within what the object can move) in confirm_frames camera B
                # frames in a row: a single blob that happens to lie on the view ray doesn't start it
                scale = max(1.0, P[2] / 1000.0)
                prev = self.cand_hits[-1] if self.cand_hits else None
                if prev is not None and (t - prev[0] > 4 * self.b_period or
                                         np.linalg.norm(P - prev[1]) > 30 * scale + 3.0 * (t - prev[0]) / 1000):
                    self.cand_hits = []
                self.cand_hits.append((t, P))
            if best is not None and len(self.cand_hits) >= self.confirm_frames:
                P, gap, (u, v) = best
                # sideways the two rays pin it down; the depth comes from frames up to confirm_us
                # apart, so start it loose (a loose sideways start let random camera A blobs in)
                k = max(1.0, P[2] / 1000.0)
                self.ekf.reset(t, P, sp=5.0 * k, sz=60.0 * k * k)
                self.ekf.add(t, self._hB, self.zB(u, v), self.RB)
                self.mode = TRACK
                self.runs_missed = {"A": 0, "B": 0}
                self.n_A, self.n_B = 0, 1
                self.t_a_used = None
                self.t_meas = t
                self.stats["confirm_ok"] += 1
                self.row.update(event=f"confirmed at {P[0]:.0f} {P[1]:.0f} {P[2]:.0f} mm (gap {gap:.1f} mm)", used=1, uv=(u, v))
                out.append(("B", "track"))
                out.append(("B", f"hint {u:.1f} {v:.1f} {max(fr['tr'], 6.0):.1f}"))
                out += self._pred_a(t)
            elif best is None and now > until:
                self.rejected.append((uA, vA, now + self.reject_us))
                self._to_acquire(out, "candidate not confirmed by camera B")
        return out

    def _pred_a(self, t_ref):
        """'pred' for camera A's next frame: the filter at that frame's middle of exposure."""
        if self.ekf.n == 0 or self.last_a_t is None:
            return []
        t_next = self.last_a_t + self.a_period
        while t_next < t_ref:
            t_next += self.a_period
        st = self.ekf.state_at(t_next - (self.expo_A - self.expo_B) / 2)     # its middle of exposure
        if st is None:
            return []
        x, Pc = st
        p = x[:3]
        if not self.depth[0] <= p[2] <= self.depth[1]:
            return []
        (u, v), _ = self.project(p)
        # projected 3 sigma: finite-difference Jacobian of the projection (1 mm steps)
        J = np.zeros((2, 3))
        for k in range(3):
            dp = p.copy()
            dp[k] += 1.0
            (u2, v2), _ = self.project(dp)
            J[:, k] = (u2 - u, v2 - v)
        C = J @ Pc[:3, :3] @ J.T
        vel = J @ x[3:6]                                     # px/s
        e = self.expo_A / 1e6
        r = self.last_a_r
        hu = r + 3 * math.sqrt(max(C[0, 0], 0)) + abs(vel[0]) * e / 2 + self.margin_a
        hv = r + 3 * math.sqrt(max(C[1, 1], 0)) + abs(vel[1]) * e / 2 + self.margin_a
        return [("A", f"pred {u:.1f} {v:.1f} {hu:.1f} {hv:.1f}")]

    def on_a(self, fr, now):
        """A camera A frame (from the Pi 3B). Returns commands."""
        out = []
        self.stats["a_frames"] += 1
        t = self.t_of_a(fr)
        cands = [(u, v) for u, v, _ in fr["cands"]]
        self.row = dict(cam="A", t=t, n=len(cands), uv=None, nis=math.nan, used=0)
        if t is None:
            self.stats["a_unmapped"] += 1
            return out
        self.last_a_t = t + (self.expo_A - self.expo_B) / 2       # frame timestamp (pred adds the shift again)
        if fr["tr"] > 0:
            self.last_a_r = fr["tr"]
        if self.mode == TRACK and self.ekf.n and self.n_A == 0:
            # first camera A frame since the start: the depth came from frames up to confirm_us
            # apart (or from a camera A blob that wasn't the object), and the projection is too
            # far from linear for an update to fix a wrong depth. Triangulate each blob with
            # camera B's ray at this moment (the filter projected into B) and start the depth there.
            ok = False
            st = self.ekf.state_at(t)
            if st is not None and cands:
                zb = self._hB(st[0][:3])[0]
                best = None
                for (u, v) in cands:
                    P, gap = self.triangulate(self.zA(u, v), zb)
                    k = max(1.0, P[2] / 1000.0)
                    if self.depth[0] <= P[2] <= self.depth[1] and gap < self.init_gap * k and (best is None or gap < best[1]):
                        best = (P, gap, (u, v))
                if best is not None:
                    P, gap, uv = best
                    k = max(1.0, P[2] / 1000.0)
                    ok = self.ekf.reanchor(t, P, sp=5.0 * k, sz=30.0 * k * k)
                    if ok:
                        self.n_A = 1
                        self.t_a_used = t
                        self.stats["a_used"] += 1
                        self.row.update(uv=uv, used=1, event=f"depth from camera A: {P[2]:.0f} mm (gap {gap:.1f} mm)")
            self._run("A", ok, out)
            if self.mode == TRACK:
                out += self._pred_a(now)
        elif self.mode == TRACK and self.ekf.n:
            zs = [self.zA(u, v) for u, v in cands]
            i, n = self._pick(t, self._hA, self.RA, zs) if zs else (None, math.inf)
            ok = i is not None and n < self.gate
            self.row.update(uv=cands[i] if i is not None else None, nis=n)
            if ok:
                if self.ekf.add(t, self._hA, zs[i], self.RA):
                    self.row["used"] = 1
                    self.stats["a_used"] += 1
                    self.n_A += 1
                    self.t_a_used = max(self.t_a_used or t, t)
                    self.t_meas = max(self.t_meas or t, t)
                else:
                    self.stats["a_old"] += 1
            elif i is not None:
                self.stats["a_gated"] += 1
            self._run("A", ok, out)
            if self.mode == TRACK:
                out += self._pred_a(now)
        elif self.mode == ACQUIRE:
            self.rejected = [r for r in self.rejected if r[2] > now]
            if fr["cmode"] in (1, 0) and cands:
                ok = [c for c in cands if all(math.hypot(c[0] - r[0], c[1] - r[1]) > 30 for r in self.rejected)]
                if ok:
                    uA, vA = ok[0]                    # darkest first
                    self.cand = (uA, vA, t, now + self.confirm_us)
                    self.cand_hits = []
                    self.mode = CONFIRM
                    self.stats["acq"] += 1
                    seg = self.ray_in_b(uA, vA)
                    self.row.update(event=f"candidate at {uA:.0f} {vA:.0f} in camera A", uv=(uA, vA))
                    out.append(("B", "line %.1f %.1f %.1f %.1f %.1f" % (*seg, 10 + max(fr["tr"], 6.0) / 2)))
        return out

    def ready(self, sd_lat=10.0, sd_depth=25.0, a_age=2.5):
        """Enough to aim: tracking, camera A agreed within the last a_age of its frame periods (only
        camera A fixes the depth: without it the depth drifts on camera B's rays alone), and the
        position is settled: sd below sd_lat mm sideways and sd_depth mm in depth up to 1 m (beyond,
        times z / 1 m and (z / 1 m)^2, like the measurement error). After a wrong start (camera A's
        candidate crossing camera B's blob at the wrong depth) this keeps the galvo still until
        camera A has confirmed it, or it is dropped after lost_runs camera A frames."""
        if not (self.mode == TRACK and self.ekf.n >= 3 and self.n_A >= 1 and self.t_a_used is not None):
            return False
        if self.ekf.t - self.t_a_used > a_age * self.a_period + (self.expo_A - self.expo_B) / 2:
            return False
        x, P = self.ekf.x, self.ekf.P
        k = max(1.0, x[2] / 1000.0)
        return max(P[0, 0], P[1, 1]) < (sd_lat * k) ** 2 and P[2, 2] < (sd_depth * k * k) ** 2

    def aim_point(self, t_aim, coast_us=30_000):
        """Filter position at t_aim, or None (not tracking, coasting too long, out of range)."""
        if not self.ready() or self.t_meas is None or t_aim - self.t_meas > coast_us + 20_000:
            return None
        P, _ = self.ekf.at(t_aim)
        if not self.depth[0] <= P[2] <= self.depth[1]:
            return None
        return P
