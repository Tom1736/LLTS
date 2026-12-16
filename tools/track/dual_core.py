"""Fusion core of the dual-rate pipeline (plan.md): no hardware, so it runs in tests (sim_dual.py)
and on the Pi 4B inside follow3d_dual.py.

Cameras (roles; since 2026-12-08 camera A runs on the Pi 4B, camera B on the Pi 3B):
  A  acam.c on the Pi 4B (this Pi; the stereo calibration's camera B, Fusion(acam_cal="B")):
     1280x800 pixels. FAST: a band at 1 ms exposure, ~805 fps, following its own prediction;
     SLOW (after 2 FAST misses, and for acquisition): whole frames at 100 fps, 9.75 ms exposure.
     Each frame line says its rows (y0 h), exposure and mode (cmode).
  B  fastcam.c on the Pi 3B (the calibration's camera A): bands of the 640x400 mode at 400 fps
     (u_full = 2 u + 0.5), phase locked to the pulse; lines over the UART.
Both send aimcam_crop-style frame lines (parse_dual).

Time: everything is on the Pi 4B's CLOCK_MONOTONIC in us, in the convention of a 1 ms exposure's
  V4L2 timestamp (EXPO_REF; the time base of the galvo delay test). A frame of exposure e is at
  timestamp - (e - 1 ms) / 2, so all frames compare by their middle of exposure: the OV9281 ends its
  global-shutter exposure at a fixed point before the timestamp (checked optically with
  timing_check.py on 2026-12-15: 9.75 ms frames within ~15 us of this, bands of 64-240 rows alike,
  SLOW_FIX_US). e is the exposure the frame really had (acam's expo_us: after an exposure increase
  the first frame still has the old one). The remote camera's (Pi 3B) frames are put
  on this clock through the shared 10 Hz reference pulse: both cameras print since_us = frame
  timestamp - its reference edge, and the local camera's frames give each edge's time here
  (ClockMap):  t_remote = edge_local + since_remote + remote_offset_us. remote_offset_us (0 by
  default) is the optical offset between the two Pis that timing_check.py measured (+5..+18 us,
  within its noise: both Pis timestamp frames and pulse edges alike).

Filter (EKF): position, speed and acceleration in 3D (the calibration's camera A frame, mm), white-jerk process
  noise q (as follow3d_crop's CA3, now coupled). Each camera's blob is its own measurement, the
  view ray in normalised undistorted coordinates, at that frame's own time. Camera B updates the
  filter every 2.5 ms, camera A every ~1.25 ms in FAST (every 10 ms in SLOW); only the two together
  fix the depth. A measurement older than the filter's time (camera B's lines come ~2-3 ms after
  their frame over the UART; camera A's SLOW frames take long to search) is handled by going back to the saved state before it and
  applying the later measurements again (EKF.add).

Modes:
  TRACK    both cameras search small windows around their own predictions. Camera A gets
           "pred u v hu hv" (the filter projected into A at its next frame: a second-order Taylor
           step of the state) when it missed (its SLOW search starts there) or follows something
           else than the blob the filter took; camera B gets hints when it follows the wrong blob.
           lost_runs camera B frames in a row without an accepted blob, or a_lost_us without an
           accepted camera A measurement (e.g. after a wrong start: no depth fix), end it: ACQUIRE.
  ACQUIRE  camera B idles ("idle"), camera A searches whole SLOW frames ("acq"). A blob there is a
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
MATCH_EDGE_US = 50_000       # the two Pis' edges are the same edge if their realtimes are this close
EXPO_REF = 1000.0            # frame times are in the convention of a 1 ms exposure's timestamp
# Measured optically 2026-12-14 (timing_check.py, laser dot on a 2 Hz sine, 4 runs): camera A's
# SLOW frames (9.75 ms) are 1.73-2.05 ms later than "timestamp - (exposure - 1 ms) / 2" says, for
# bands of 64-240 rows alike; long-exposure frames get this back. Camera B against camera A's FAST
# frames: +42..+140 us with no offset, so the remote offset is -100 us (was -160).
# Re-measured 2026-12-15: both numbers above were artefacts of the test. (1) The first SLOW frame
# after FAST still has FAST's 1 ms exposure (now reported so by acam's expo_us) and was averaged with
# the real 9.75 ms ones. (2) timing_check.py moved the galvo from its frame-event loop, so the dot's
# lag behind the sine depended on camera A's mode and band height (~250-400 us between subsets).
# With the galvo on its own 0.5 ms clock and camera B's dot path as the reference (3 runs, bands
# 64/160/240): the later SLOW frames are 4375..4413 us before FAST against the model's 4379; the first
# SLOW frame -27..-54 us, the first FAST frames after SLOW within +-30 us; camera B +5..+18 us.
# So no correction: SLOW_FIX_US 0 (kept as the place for one), remote offset 0.
SLOW_FIX_US = 0.0
SLOW_EXPO_US = 5000.0        # frames exposed longer than this are SLOW frames


def expo_shift(expo):
    """Frame timestamp minus its time in the EXPO_REF convention, us, for an exposure in us."""
    e = expo or EXPO_REF
    return (e - EXPO_REF) / 2 - (SLOW_FIX_US if e > SLOW_EXPO_US else 0.0)
TRACK, ACQUIRE, CONFIRM = "track", "acquire", "confirm"


def parse_dual(line):
    """An acam / fastcam frame line: parse_line's dict plus EXTRA, or None."""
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
    """The remote camera's (Pi 3B) frame times on this Pi's clock, through the reference edges both
    cameras see: the local camera's frames give each edge's time here (add_local), a remote frame
    is its edge's time here + its since_us + remote_offset_us (remote_time).
    An edge the local camera hasn't reported yet (camera B's frames name a new edge ~1-20 ms before
    camera A's next frame does: 16 % of camera B's frames were unmapped on 2026-12-14) is extrapolated
    from the newest known edge by whole pulse periods (the pulse is the Pi 4B's hardware PWM, so its
    period, measured here from consecutive local edges, is steady to well under a microsecond).
    A frame only needs the reference (since_us >= 0 and an edge), not fastcam's phase lock: its since_us
    is its own timestamp against the edge, right whatever its phase error. (Until 2026-12-15 unlocked
    frames were dropped: at 400 fps, where fastcam's lock wobbles around its 50 us limit, 21 % of
    camera B's frames.)"""

    PERIOD_US = 100_000.0

    def __init__(self, remote_offset_us=0.0):
        self.edges = {}              # local edge realtime (us) -> the edge on this clock (us)
        self.remote_offset_us = remote_offset_us
        self.period = self.PERIOD_US # local clock us per pulse period, refined from the edges
        self.n_extrap = 0

    def add_local(self, fr):
        if fr["since"] >= 0 and fr["edge"] > 0:
            mono = fr["ts"] - fr["since"]
            if fr["edge"] not in self.edges and self.edges:
                e0 = max(self.edges)
                n = round((fr["edge"] - e0) / self.PERIOD_US)
                if 1 <= n <= 3:
                    p = (mono - self.edges[e0]) / n
                    if abs(p / self.PERIOD_US - 1) < 1e-3:
                        self.period += 0.1 * (p - self.period)
            self.edges[fr["edge"]] = mono
            if len(self.edges) > 40:
                for k in sorted(self.edges)[:-20]:
                    del self.edges[k]

    def remote_time(self, fr):
        """A remote frame's timestamp on this clock, or None."""
        if fr["since"] < 0 or fr["edge"] <= 0:
            return None
        best = None
        for e, mono in self.edges.items():
            d = abs(e - fr["edge"])
            if d < MATCH_EDGE_US and (best is None or d < best[0]):
                best = (d, mono)
        if best is None and self.edges:            # a newer edge than the local camera has reported
            e0 = max(self.edges)
            n = round((fr["edge"] - e0) / self.PERIOD_US)
            if 1 <= n <= 2 and abs(fr["edge"] - e0 - n * self.PERIOD_US) < MATCH_EDGE_US:
                self.n_extrap += 1
                best = (0, self.edges[e0] + n * self.period)
        return None if best is None else best[1] + fr["since"] + self.remote_offset_us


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

    def __init__(self, S, q=1e10, a_px=1.5, b_px=1.0, lost_runs=5, gate_nis=16.0, remote_offset_us=0.0,
                 depth=(200.0, 6000.0), init_gap=40.0, confirm_us=50_000, a_slow_us=10_000.0, a_age_us=25_000.0,
                 b_old_us=25_000.0, b_period_us=2_500.0, margin_a=20.0, hint_us=20_000, pred_a_us=4_000, reject_us=1_000_000,
                 confirm_frames=2, a_lost_us=60_000.0, b_lost_us=60_000.0, acam_cal="B", local="A",
                 init_sv=3000.0, init_sa=3e4, reanchor_sv=1500.0, assoc_us=4000.0, assoc_gap=3.0, assoc_mm_per_ms=2.0):
        """acam_cal: the stereo calibration's camera ("A" or "B") that camera A (acam, the switching
        full-resolution camera) is; camera B (fastcam, 640x400 bands) is the other one. local: the
        camera ("A" or "B") on this Pi, whose frames give the clock; the other is remote.
        Since 2026-12-08: acam on the Pi 4B (calibration camera B, local), fastcam on the Pi 3B."""
        self.S = S
        self.ekf = EKF(q)
        self.clock = ClockMap(remote_offset_us)
        self.local = local
        self.lost_runs, self.gate, self.depth, self.init_gap = lost_runs, gate_nis, depth, init_gap
        self.confirm_us, self.b_period, self.margin_a = confirm_us, b_period_us, margin_a
        self.b_old_us, self.b_lost = b_old_us, b_lost_us
        self.a_slow, self.a_age, self.a_lost = a_slow_us, a_age_us, a_lost_us
        self.t_a_start = None        # TRACK start, for camera A's loss rule
        self.hint_us, self.pred_a_us, self.reject_us, self.confirm_frames = hint_us, pred_a_us, reject_us, confirm_frames
        self.cand_hits = []          # CONFIRM: (t, P) of camera B frames that agreed
        # start of a track: speed / acceleration uncertainty (1 sigma, mm/s, mm/s^2), and the speed's
        # after camera A's first frame re-places the depth (reanchor)
        self.init_sv, self.init_sa, self.reanchor_sv = init_sv, init_sa, reanchor_sv
        # camera B follows camera A (2026-12-16): camera A's blob of the object (the one at acam's own
        # target, else the one the filter used) is the reference; camera B's candidates must lie on its
        # view ray (gap < assoc_gap + assoc_mm_per_ms per ms between the frames, depth-scaled) if it is
        # at most assoc_us old. assoc_us = 0: off (the old rule, the filter's prediction alone)
        self.assoc_us, self.assoc_gap, self.assoc_mm_per_ms = assoc_us, assoc_gap, assoc_mm_per_ms
        self.a_ref = None            # (t, u, v): camera A's newest blob of the object
        self.acam_cal = acam_cal
        self.a_px, self.b_px = a_px, b_px
        self.set_stereo(S)
        self.mode = ACQUIRE
        self.runs_missed = {"A": 0, "B": 0}
        self.cand = None             # CONFIRM: (uA, vA, t_A, t_until)
        self.rejected = []           # (uA, vA, until)
        self.fails = []              # (uA, vA, count, last time): spots whose candidates keep failing
        self.last_hint = {"A": -1e18, "B": -1e18}
        self.t_meas = None           # last accepted measurement (us)
        self.n_A = self.n_B = 0      # accepted measurements since the filter started
        self.t_a_used = None         # camera A's last accepted measurement (us): the depth's age
        self.t_b_used = None         # camera B's last accepted measurement (us)

    def set_stereo(self, S):
        """Use stereo calibration S (also after the start-of-run recalibration)."""
        self.S = S
        self.Rt = np.asarray(S.R, float).T                    # calibration B from A: Q = Rt (P - t)
        self.tvec = np.asarray(S.t, float).reshape(3)
        cal = {"A": (self._h_calA, S.KA, S.dA), "B": (self._h_calB, S.KB, S.dB)}
        self._hA, self.KA_, self.dA_ = cal[self.acam_cal]                 # camera A's (acam's) model
        self._hB, self.KB_, self.dB_ = cal["B" if self.acam_cal == "A" else "A"]
        fA, fB = float(self.KA_[1, 1]), float(self.KB_[1, 1])
        self.RA = np.eye(2) * (self.a_px / fA) ** 2
        self.RB = np.eye(2) * (2 * self.b_px / fB) ** 2     # b_px in 640x400 px
        self.expo_A = 9750.0
        self.last_b = None
        self.last_a_t = None         # camera A's last frame timestamp on this clock
        self.a_fast = 1250.0         # camera A's fast-mode frame period (us), from its frames
        self.last_a_fast = False     # its last frame was a fast-mode (band) frame
        self.last_pred_a = -1e18     # when the last "pred" went to camera A (this clock, us)
        self.last_a_r = 15.0         # its object radius, px
        self.row = {}
        self.stats = dict(acq=0, confirm_ok=0, confirm_fail=0, lost=0, a_used=0, b_used=0, a_frames=0, b_frames=0,
                          a_unmapped=0, b_unmapped=0, a_old=0, a_gated=0, b_gated=0)

    # ---- camera models (normalised, undistorted coordinates). The filter's frame is the stereo
    #      calibration's camera A (the galvo calibration's frame too). "A" / "B" in this class are
    #      the cameras' roles (A = acam, B = fastcam); acam_cal says which calibration camera acam is.
    @staticmethod
    def _h_calA(p):
        x, y, z = p
        return np.array([x / z, y / z]), np.array([[1 / z, 0, -x / z / z], [0, 1 / z, -y / z / z]])

    def _h_calB(self, p):
        Q = self.Rt @ (p - self.tvec)
        x, y, z = Q
        J = np.array([[1 / z, 0, -x / z / z], [0, 1 / z, -y / z / z]]) @ self.Rt
        return np.array([x / z, y / z]), J

    def zA(self, u, v):
        """Camera A (acam) pixel, 1280x800 -> normalised coordinates of its calibration camera."""
        return undistort_full(u, v, self.KA_, self.dA_)

    def zB(self, u6, v6):
        """Camera B (fastcam) pixel, 640x400 -> normalised coordinates of its calibration camera."""
        return undistort_full(2 * u6 + 0.5, 2 * v6 + 0.5, self.KB_, self.dB_)

    def frame_t(self, fr, cam):
        """Frame of camera cam -> its time on this clock in the convention of a 1 ms exposure's
        timestamp (EXPO_REF): timestamp - (exposure - EXPO_REF) / 2, so frames of any exposure
        compare by their middle of exposure. None for a remote frame that can't be mapped yet."""
        if cam == self.local:
            self.clock.add_local(fr)
            t = fr["ts"]
        else:
            t = self.clock.remote_time(fr)
            if t is None:
                return None
        return t - expo_shift(fr["expo"])

    # ---- geometry helpers
    def _cal_px(self, P):
        uA, vA, uB, vB = self.S.project(np.asarray(P, float))
        return (uA, vA), (uB, vB)

    def project(self, P):
        """3D point (or N x 3) -> camera A (acam) pixel 1280x800 and camera B (fastcam) pixel 640x400."""
        a, b = self._cal_px(P)
        if self.acam_cal == "B":
            a, b = b, a
        return (float(a[0][0]), float(a[1][0])), ((float(b[0][0]) - 0.5) / 2, (float(b[1][0]) - 0.5) / 2)

    def pred_px(self, cam, t):
        """Where the filter puts the object at time t in camera cam's pixels (A 1280x800, B 640x400),
        before that frame's update: the innovation logged with each frame is the blob minus this."""
        st = self.ekf.state_at(t) if self.ekf.n else None
        if st is None:
            return None
        a, b = self.project(st[0][:3])
        return a if cam == "A" else b

    def ray_in_b(self, uA, vA, z0=None, z1=None):
        """Camera A pixel's view ray over the depth range (or z0..z1 mm) as a segment in camera B (640x400)."""
        x, y = self.zA(uA, vA)
        d = np.array([x, y, 1.0])
        z0 = max(self.depth[0], 300.0) if z0 is None else z0
        z1 = self.depth[1] if z1 is None else z1
        P = np.array([d * z0, d * z1])                       # in acam's calibration camera
        if self.acam_cal == "B":
            P = P @ np.asarray(self.S.R, float).T + self.tvec   # -> calibration camera A: P = R Q + t
        a, b = self._cal_px(P)
        uB, vB = a if self.acam_cal == "B" else b
        return ((uB[0] - 0.5) / 2, (vB[0] - 0.5) / 2, (uB[1] - 0.5) / 2, (vB[1] - 0.5) / 2)

    def triangulate(self, za, zb):
        """Normalised camera A (acam) and camera B (fastcam) coordinates -> (P, gap mm)."""
        if self.acam_cal == "B":
            za, zb = zb, za                                  # -> calibration A, calibration B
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
        self.a_ref = None
        self.ekf.n = 0
        self.runs_missed = {"A": 0, "B": 0}
        self.row["event"] = why
        out += [("A", "acq"), ("B", "idle")]

    def _run(self, cam, ok, out, t=None):
        """One search run (a frame of camera cam at time t) in TRACK. Camera B: lost_runs frames in a
        row without the object end the track. Camera A: a_lost_us without an accepted measurement
        (its frames come at ~800 fps in fast mode and 100 fps in slow mode, so frames don't count)."""
        if ok:
            self.runs_missed[cam] = 0
            return
        self.runs_missed[cam] += 1
        if cam == "B" and self.runs_missed[cam] >= self.lost_runs:
            self._to_acquire(out, f"lost: {self.lost_runs} runs of camera B without the object")
        elif cam == "A" and t is not None:
            last = self.t_a_used if self.t_a_used is not None else self.t_a_start
            if last is not None and t - last > self.a_lost:
                self._to_acquire(out, f"lost: no camera A measurement for {self.a_lost / 1000:.0f} ms")

    def _reject(self, uA, vA, now):
        """A camera A candidate that wasn't confirmed: skip that spot for reject_us, doubled for each
        further failure there within a minute (up to 32x). 2026-12-14: 301 of 394 candidates failed,
        mostly the same few spots at camera A's right and top edges (things camera B can't see at
        the wall's depth), each blocking acquisition for up to confirm_us, again every second."""
        self.fails = [f for f in self.fails if now - f[3] < 60e6]
        k = 0
        for i, f in enumerate(self.fails):
            if math.hypot(f[0] - uA, f[1] - vA) <= 30:
                k = f[2] + 1
                self.fails[i] = (uA, vA, k, now)
                break
        else:
            self.fails.append((uA, vA, 0, now))
        self.rejected.append((uA, vA, now + self.reject_us * 2 ** min(k, 5)))

    def _pick(self, t, h, R, zs):
        """The candidate with the smallest NIS at time t: (index, nis) or (None, inf)."""
        best = (None, math.inf)
        for i, z in enumerate(zs):
            n, _ = self.ekf.nis(t, h, z, R)
            if n < best[1]:
                best = (i, n)
        return best

    def on_b(self, fr, now):
        """A camera B (fastcam) frame. Returns commands."""
        out = []
        self.stats["b_frames"] += 1
        self.last_b = fr
        t = self.frame_t(fr, "B")
        cands = [(u, v) for u, v, _ in fr["cands"]]
        self.row = dict(cam="B", t=t, n=len(cands), uv=None, nis=math.nan, used=0)
        if t is None:
            self.stats["b_unmapped"] += 1
            return out
        if self.mode == TRACK and self.ekf.n and (t < self.ekf.t - self.b_old_us or self.ekf.state_at(t) is None):
            # far behind the filter (camera B's lines came late, e.g. the Pi 3B throttled): neither a
            # measurement nor a miss. Late lines would end the track, and each would replay the camera
            # A updates since its time: once the fusion falls behind, that kept it behind
            self.stats["b_old"] = self.stats.get("b_old", 0) + 1
            return out
        if self.mode == TRACK and self.ekf.n:
            self.row["pred"] = self.pred_px("B", t)
            zs = [self.zB(u, v) for u, v in cands]
            ref = self.a_ref if (self.assoc_us > 0 and self.a_ref is not None
                                 and abs(t - self.a_ref[0]) <= self.assoc_us) else None
            anchor = None
            if ref is not None:
                # only candidates on camera A's view ray of the object count
                za = self.zA(ref[1], ref[2])
                lim = self.assoc_gap + self.assoc_mm_per_ms * abs(t - ref[0]) / 1000
                okc = []
                for j, z in enumerate(zs):
                    P, gap = self.triangulate(za, z)
                    k = max(1.0, P[2] / 1000.0)
                    if self.depth[0] <= P[2] <= self.depth[1] and gap < lim * k:
                        okc.append((j, P))
                i, n = self._pick(t, self._hB, self.RB, [zs[j] for j, _ in okc]) if okc else (None, math.inf)
                if i is not None:
                    i, P = okc[i]
                    if n >= self.gate:
                        # the filter drifted off the object: re-place it there, if the depth is near the
                        # filter's (a blob of something else in the same rows gives another depth)
                        st = self.ekf.state_at(t)
                        if st is not None and abs(P[2] - st[0][2]) <= 0.25 * st[0][2]:
                            anchor = P
                        else:
                            i, n = None, math.inf
                elif zs:
                    self.stats["b_off_ray"] = self.stats.get("b_off_ray", 0) + 1
            else:
                i, n = self._pick(t, self._hB, self.RB, zs) if zs else (None, math.inf)
            ok = i is not None and (n < self.gate or anchor is not None)
            self.row.update(uv=cands[i] if i is not None else None, nis=n)
            if anchor is not None:
                kk = max(1.0, anchor[2] / 1000.0)
                ok = self.ekf.reanchor(t, anchor, sp=5.0 * kk, sz=30.0 * kk * kk, sv=self.reanchor_sv)
                if ok:
                    self.stats["b_reanchor"] = self.stats.get("b_reanchor", 0) + 1
                    self.row["event"] = f"re-placed from cameras A + B: {anchor[2]:.0f} mm (NIS {n:.0f})"
            if ok and (anchor is not None or self.ekf.add(t, self._hB, zs[i], self.RB)):
                self.row["used"] = 1
                self.stats["b_used"] += 1
                self.n_B += 1
                self.t_b_used = max(self.t_b_used or t, t)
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
                if ref is not None:
                    # camera A sees it: search camera B along camera A's view ray, around the filter's depth
                    z = min(max(P[2], self.depth[0]), self.depth[1])
                    dz = 150.0 * max(1.0, z / 1000.0) ** 2
                    seg = self.ray_in_b(ref[1], ref[2], max(self.depth[0], z - dz), min(self.depth[1], z + dz))
                    self.last_hint["B"] = now
                    out.append(("B", "line %.1f %.1f %.1f %.1f %.1f" % (*seg, 12.0)))
                elif self.depth[0] <= P[2] <= self.depth[1]:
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
                self.ekf.reset(t, P, sp=5.0 * k, sz=60.0 * k * k, sv=self.init_sv, sa=self.init_sa)
                self.ekf.add(t, self._hB, self.zB(u, v), self.RB)
                self.mode = TRACK
                self.runs_missed = {"A": 0, "B": 0}
                self.n_A, self.n_B = 0, 1
                self.t_a_used = None
                self.t_b_used = t
                self.t_a_start = t
                self.t_meas = t
                self.stats["confirm_ok"] += 1
                self.row.update(event=f"confirmed at {P[0]:.0f} {P[1]:.0f} {P[2]:.0f} mm (gap {gap:.1f} mm)", used=1, uv=(u, v))
                out.append(("B", "track"))
                out.append(("B", f"hint {u:.1f} {v:.1f} {max(fr['tr'], 6.0):.1f}"))
                out += self._pred_a(t)
            elif best is None and now > until:
                self._reject(uA, vA, now)
                self._to_acquire(out, "candidate not confirmed by camera B")
        return out

    def _pred_a(self, t_ref, slow=True):
        """'pred' for camera A: the filter at the middle of exposure of camera A's first frame after
        t_ref (the time the command gets there), projected, with a 3 sigma window. slow: that frame
        is a slow-mode frame (whole frame, 100 fps, ~10 ms exposure), else a fast band frame."""
        if self.ekf.n == 0 or self.last_a_t is None:
            return []
        period = self.a_slow if slow else self.a_fast
        expo = self.expo_A if slow == (not self.last_a_fast) else (9750.0 if slow else 1000.0)
        t_next = self.last_a_t + period
        if t_next < t_ref:
            t_next += period * math.ceil((t_ref - t_next) / period)
        st = self.ekf.state_at(t_next - expo_shift(expo))          # its middle of exposure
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
        e = expo / 1e6
        r = self.last_a_r
        hu = r + 3 * math.sqrt(max(C[0, 0], 0)) + abs(vel[0]) * e / 2 + self.margin_a
        hv = r + 3 * math.sqrt(max(C[1, 1], 0)) + abs(vel[1]) * e / 2 + self.margin_a
        return [("A", f"pred {u:.1f} {v:.1f} {hu:.1f} {hv:.1f}")]

    def _steer_a(self, fr, now, ok, uv):
        """Camera A finds its own way in fast mode (band, own filter). It gets a "pred" when it
        missed (after 2 misses it searches whole frames at 100 fps, starting at the pred), when it
        searches whole frames, or when it follows something else than the blob the filter took."""
        if now - self.last_pred_a < self.pred_a_us:
            return []
        slow = fr["miss"] >= 1 or fr["cmode"] != 0 or fr["h"] >= 800
        wrong = False
        if fr["trk"] == 1 and not slow:
            r = max(fr["tr"], 8.0)
            if uv is not None:
                wrong = math.hypot(fr["tu"] - uv[0], fr["tv"] - uv[1]) > max(24.0, 2 * r)
            elif not ok and self.n_A >= 3:
                wrong = True                 # it found something, but not what the filter expects
        if not (slow or wrong):
            return []
        self.last_pred_a = now
        return self._pred_a(now + 2000, slow=slow)

    def on_a(self, fr, now):
        """A camera A (acam) frame. Returns commands."""
        out = []
        self.stats["a_frames"] += 1
        t = self.frame_t(fr, "A")
        if t is not None:
            self.expo_A = fr["expo"] or self.expo_A
        cands = [(u, v) for u, v, _ in fr["cands"]]
        self.row = dict(cam="A", t=t, n=len(cands), uv=None, nis=math.nan, used=0)
        if t is None:
            self.stats["a_unmapped"] += 1
            return out
        ts_a = t + expo_shift(self.expo_A)                     # frame timestamp (pred adds the shift again)
        fast = fr["h"] < 800 and fr["cmode"] == 0
        if fast and self.last_a_fast and self.last_a_t is not None and 0 < ts_a - self.last_a_t < 5000:
            self.a_fast += 0.1 * (ts_a - self.last_a_t - self.a_fast)
        self.last_a_t, self.last_a_fast = ts_a, fast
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
                    ok = self.ekf.reanchor(t, P, sp=5.0 * k, sz=30.0 * k * k, sv=self.reanchor_sv)
                    if ok:
                        self.n_A = 1
                        self.t_a_used = t
                        self.stats["a_used"] += 1
                        self.row.update(uv=uv, used=1, event=f"depth from camera A: {P[2]:.0f} mm (gap {gap:.1f} mm)")
            self._run("A", ok, out, t)
            if self.mode == TRACK:
                out += self._steer_a(fr, now, ok, None)
        elif self.mode == TRACK and self.ekf.n:
            self.row["pred"] = self.pred_px("A", t)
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
            self._run("A", ok, out, t)
            if self.mode == TRACK:
                out += self._steer_a(fr, now, ok, cands[i] if ok else None)
        elif self.mode == CONFIRM and now > self.cand[3] + 4 * self.b_period:
            # no camera B frame ended it (camera B silent or off this clock): don't wait forever
            self._reject(self.cand[0], self.cand[1], now)
            self._to_acquire(out, "candidate not confirmed: no camera B frames")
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
        if self.mode == TRACK and cands:
            # camera A's blob of the object, the reference for camera B's candidates: the one the filter
            # used, else the one at acam's own target (acam follows the object itself in its bands; when
            # the filter drifted off, that is still the object)
            ref = self.row["uv"] if self.row.get("used") and self.row.get("uv") is not None else None
            if ref is None and fr["trk"] == 1:
                dd = [math.hypot(u - fr["tu"], v - fr["tv"]) for u, v in cands]
                j = int(np.argmin(dd))
                if dd[j] <= max(12.0, 2 * max(fr["tr"], 8.0)):
                    ref = cands[j]
            if ref is not None:
                self.a_ref = (t, float(ref[0]), float(ref[1]))
        if self.mode == TRACK and self.t_b_used is not None and t - self.t_b_used > self.b_lost:
            # camera B silent (stopped, or its lines lost): camera A alone doesn't hold the depth
            self._to_acquire(out, f"lost: no camera B measurement for {self.b_lost / 1000:.0f} ms")
        return out

    def ready(self, sd_lat=10.0, sd_depth=25.0):
        """Enough to aim: tracking, camera A agreed within the last a_age_us (only
        camera A fixes the depth: without it the depth drifts on camera B's rays alone), and the
        position is settled: sd below sd_lat mm sideways and sd_depth mm in depth up to 1 m (beyond,
        times z / 1 m and (z / 1 m)^2, like the measurement error). After a wrong start (camera A's
        candidate crossing camera B's blob at the wrong depth) this keeps the galvo still until
        camera A has confirmed it, or it is dropped after lost_runs camera A frames."""
        if not (self.mode == TRACK and self.ekf.n >= 3 and self.n_A >= 1 and self.t_a_used is not None):
            return False
        if self.ekf.t - self.t_a_used > self.a_age + expo_shift(self.expo_A):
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
