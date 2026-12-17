#!/usr/bin/env python3
"""Stereo aiming with sensor bands and prediction: follow3d.py for aimcam_crop. Runs on the Pi 4B.
Copy of follow3d.py (which stays the working version) with these changes:

Cameras: aimcam_crop on both Pis, 400 fps. This Pi starts its own; the Pi 3B runs
  ~/llts/tools/track/aimcam3d_crop.sh. Each camera reads only a band of rows around its target and
  moves it with its own constant-acceleration filter (aimcam_crop.c); its frame lines also carry the
  band and the camera's target.
Hints: the stereo match decides which blob is the object. A camera that follows another blob, or
  none, gets "hint u v r" (this Pi: UDP to localhost; the Pi 3B: over the UART and over UDP), and
  while the object is lost both get the filter's prediction as a hint. When both cameras see blobs
  but no pair has agreed for DISAGREE_US (each follows something else), one camera gets the other's
  view ray as a line (its epipolar line, "line u1 v1 u2 v2 r"); the cameras take turns, so the one
  on the wrong blob is moved to the blob the other one sees.
Prediction: a constant-acceleration Kalman filter per axis (position, speed, acceleration) on the
  triangulated position, in camera B's frame time (V4L2 timestamps of this Pi). The galvo is aimed
  at the filter's position for the moment the mirrors show the command:
      t_aim = t_command + D + hold * frame period
  D = command -> spot seen in camera B at half of its move, measured at start (delay test, below),
  in the same time base as the object's measurements (frame timestamps), so the offset between a
  frame's exposure and its timestamp cancels. hold: a command stays until the next one, a frame
  later, so aim at the middle of that time (0.5).
Delay test (at start, after the zero): camera B's band is fixed on the laser spot, the galvo makes
  --delay-steps steps of 0.1 V (one DAC write, ~3 px across) at random moments, and a ramp (start
  D0, rise tau) is fitted to the spot's position in the frames around the steps: D = D0 + tau / 2.
  Repeated with --delay-only to check it.
Zero: both cameras sweep (no target) while the laser spots are measured.
Frame recording: aimcam_crop -R dir (raw bands, every -N th frame), e.g. here
  follow3d_crop.py -- -R ~/runs/bands_B and on the Pi 3B aimcam3d_crop.sh 0 -R ~/runs/bands_A.

Laser safety: the beam scans the zero grid and the delay steps at start and then follows the object,
so keep faces out of the area the galvo can reach.

usage: follow3d_crop.py [--fps 400] [--q MM2_S5] [--lead-ms D | --no-delay-test] [--hold 0.5]
                        [--delay-steps N] [--delay-only] [follow3d.py's options] [-- aimcam_crop options]
"""
import argparse
import datetime
import glob
import json
import math
import os
import queue
import random
import select
import signal
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
from galvo_move import POS_FILE, Galvo, _boot_id, read_pos  # noqa: E402
from stereo_pair import Pairer, parse_line  # noqa: E402
from uart_check import open_port  # noqa: E402
import numpy as np  # noqa: E402
import jump_guard  # noqa: E402
import galvo as gmodel  # noqa: E402  (tools/stereo/galvo.py, the two-mirror model)
import stereo  # noqa: E402

MAX_AGE_US = 30_000          # don't aim from (or even match) a pair whose own frame is older than this
UNDIST_ITERS = 10
NEAR_MM = 0.05
ZERO_SETTLE_US = 30_000
ZERO_FRAMES = 6
ZERO_TIMEOUT_S = 2.0
SYNC_OFFSET_US = -160.0      # camera B's frames start 160 us late (sync_check.py, 2026-12-01)
COAST_US = 30_000            # aim from the filter's prediction for this long after the last measurement
RESET_US = 100_000           # start the filter again after this long without a measurement
HINT_US = 20_000             # at most one hint per camera this often
DISAGREE_US = 25_000         # blobs in both cameras but no pair agreeing for this long: send a view ray
DEFAULT_LEAD_MS = 2.5        # D when the delay test is skipped and no --lead-ms is given
EXTRA = ("y0", "h", "gain", "trk", "tu", "tv", "tr", "unc")


def parse_crop(line):
    """An aimcam_crop frame line: parse_line's dict plus the band fields (EXTRA) after the blob list."""
    fr = parse_line(line)
    if fr is None:
        return None
    f = line.split()
    try:
        k = int(f[14])
        e = f[15 + 3 * k:23 + 3 * k]
        if len(e) == 8:
            for name, conv, v in zip(EXTRA, (int, int, float, int, float, float, float, int), e):
                fr[name] = conv(v)
    except (ValueError, IndexError):
        pass
    fr["raw"] = line.strip()
    for name, d in zip(EXTRA, (0, 400, 1.0, 0, -1.0, -1.0, 0.0, 0)):
        fr.setdefault(name, d)
    return fr


class PairerCrop(Pairer):
    """stereo_pair.Pairer for aimcam_crop lines (parse_crop)."""

    def poll(self):
        while True:
            try:
                data = self.sock.recv(1024)
            except BlockingIOError:
                break
            try:
                fr = parse_crop(data.decode(errors="replace"))
            except ValueError:
                continue
            if fr is not None:
                fr["via"] = "udp"
                self.add_peer(fr)
        self._expire(time.monotonic_ns() // 1000)


def full(u):
    """640x400 aimcam pixels -> 1280x800 calibration pixels."""
    return 2 * np.asarray(u, float) + 0.5


def _exit(signum, frame):
    raise SystemExit(128 + signum)


def candidates(fr):
    """Blobs of one frame as (u, v) in 640x400 px: aimcam -k's list, else its single object."""
    c = [(u, v) for u, v, _ in fr.get("cands", [])]
    if not c and fr["mode"] > 0:
        c = [(fr["ou"], fr["ov"])]
    return c


def undistort(pts, K, dist):
    """stereo.undistort for a handful of 640x400 points, in plain floats (numpy's per-call
    overhead dominates for k <= 8 points: ~10x faster on the Pi). Returns two lists (x, y)."""
    k1, k2, p1, p2, k3 = (float(c) for c in dist)
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    xs, ys = [], []
    for u, v in pts:
        xd, yd = (2 * u + 0.5 - cx) / fx, (2 * v + 0.5 - cy) / fy        # 1280x800 px -> normalised
        x, y = xd, yd
        for _ in range(UNDIST_ITERS):
            r2 = x * x + y * y
            rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
            x = (xd - (2 * p1 * x * y + p2 * (r2 + 2 * x * x))) / rad      # same order as stereo.undistort
            y = (yd - (p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)) / rad
        xs.append(x)
        ys.append(y)
    return xs, ys


def gap_scale(z):
    """The rays' gap for a fixed error in px grows with depth: --max-gap holds up to 1 m, beyond
    that it (and a gap's cost) is scaled by z / 1 m."""
    return max(1.0, z / 1000.0)


def meas_at(meas, z):
    """Measurement variances X, Y, Z (mm^2) at depth z: --meas-mm holds up to 1 m; beyond, a fixed
    error in px makes the lateral error grow with z and the depth error with z^2 (640x400 at 3 m:
    ~30 mm depth noise)."""
    k = max(1.0, z / 1000.0) ** 2
    return [meas[0] * k, meas[1] * k, meas[2] * k * k]


def match(S, ca, cb, zlo, zhi, max_gap, max_epi, last_P):
    """Best A x B blob pair: rays that meet (epipolar error and gap, see gap_scale), depth in range,
    near the last position. Returns (P or None, gap, epi, (uA, vA, uB, vB), n_tried); P is None when no
    pair passes, the other values then describe the closest pair."""
    # Undistort every blob once (k per camera), then pair them up: the same maths as
    # Stereo.triangulate and Stereo.epipolar_px, which would undistort each of the k x k pairs
    # twice (~13 ms for 5 x 5 on the Pi 4B, more than a frame).
    xa, ya = undistort(ca, S.KA, S.dA)
    xb, yb = undistort(cb, S.KB, S.dB)
    xa, ya, xb, yb = np.array(xa), np.array(ya), np.array(xb), np.array(yb)
    ca, cb = np.asarray(ca, float), np.asarray(cb, float)
    ia, ib = np.repeat(np.arange(len(ca)), len(cb)), np.tile(np.arange(len(cb)), len(ca))
    a = np.stack([xa[ia], ya[ia], np.ones(len(ia))], -1)                # normalised, camera A
    b = np.stack([xb[ib], yb[ib], np.ones(len(ib))], -1)                # normalised, camera B
    line = a @ S.E                                                      # epipolar line in B
    epi = (line * b).sum(-1) / np.hypot(line[:, 0], line[:, 1]) * S.KB[1, 1]
    dA = a / np.linalg.norm(a, axis=-1, keepdims=True)
    dB = b @ S.R.T
    dB /= np.linalg.norm(dB, axis=-1, keepdims=True)
    w = -S.t
    bb = (dA * dB).sum(-1)
    d, e = dA @ w, dB @ w
    den = 1 - bb * bb
    s, u = (bb * e - d) / den, (e - bb * d) / den
    p1, p2 = s[:, None] * dA, S.t + u[:, None] * dB
    P, gap = (p1 + p2) / 2, np.linalg.norm(p1 - p2, axis=-1)
    uA, vA, uB, vB = full(ca[ia, 0]), full(ca[ia, 1]), full(cb[ib, 0]), full(cb[ib, 1])
    gs = np.maximum(1.0, P[:, 2] / 1000.0)                               # gap_scale
    cost = gap / gs + (NEAR_MM * np.linalg.norm(P - last_P, axis=1) if last_P is not None else 0)
    bad = (np.abs(epi) > max_epi) | (gap > max_gap * gs) | (P[:, 2] < zlo) | (P[:, 2] > zhi)
    i = int(np.argmin(np.where(bad, np.inf, cost)))
    ok = not bad[i]
    if not ok:
        i = int(np.argmin(np.abs(epi)))               # report the closest one anyway, unused
    return (P[i] if ok else None), float(gap[i]), float(epi[i]), (uA[i], vA[i], uB[i], vB[i]), len(gap)


class FastStereo:
    """match() and the spot's triangulation in plain floats for a few blobs: numpy's per-call
    overhead made one 1 x 1 match ~0.57 ms and S.triangulate ~0.6 ms on the Pi 4B (at 400 fps a
    frame is 2.5 ms). Same maths as match()."""

    def __init__(self, S):
        f = lambda m: tuple(tuple(float(v) for v in row) for row in np.asarray(m, float))   # noqa: E731
        self.S = S
        self.E, self.R = f(S.E), f(S.R)
        self.t = tuple(float(v) for v in np.asarray(S.t, float).reshape(3))
        self.fyB = float(S.KB[1, 1])

    def tri(self, xa, ya, xb, yb):
        """Normalised coordinates of one blob in A and one in B -> (P, gap, epi px)."""
        E, R, t = self.E, self.R, self.t
        l0 = xa * E[0][0] + ya * E[1][0] + E[2][0]
        l1 = xa * E[0][1] + ya * E[1][1] + E[2][1]
        l2 = xa * E[0][2] + ya * E[1][2] + E[2][2]
        epi = (l0 * xb + l1 * yb + l2) / math.hypot(l0, l1) * self.fyB
        na = math.sqrt(xa * xa + ya * ya + 1)
        a = (xa / na, ya / na, 1 / na)
        b = [R[i][0] * xb + R[i][1] * yb + R[i][2] for i in range(3)]
        nb = math.sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
        b = (b[0] / nb, b[1] / nb, b[2] / nb)
        bb = a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
        d = -(a[0] * t[0] + a[1] * t[1] + a[2] * t[2])
        e = -(b[0] * t[0] + b[1] * t[1] + b[2] * t[2])
        den = 1 - bb * bb
        sa, sb = (bb * e - d) / den, (e - bb * d) / den
        p1 = (sa * a[0], sa * a[1], sa * a[2])
        p2 = (t[0] + sb * b[0], t[1] + sb * b[1], t[2] + sb * b[2])
        P = ((p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2, (p1[2] + p2[2]) / 2)
        return P, math.dist(p1, p2), epi

    def match(self, ca, cb, zlo, zhi, max_gap, max_epi, last_P):
        """match() for len(ca) * len(cb) <= 9; else match() itself."""
        if len(ca) * len(cb) > 9:
            return match(self.S, ca, cb, zlo, zhi, max_gap, max_epi, last_P)
        xa, ya = undistort(ca, self.S.KA, self.S.dA)
        xb, yb = undistort(cb, self.S.KB, self.S.dB)
        best = worst = None
        n = 0
        for i in range(len(ca)):
            for j in range(len(cb)):
                n += 1
                P, gap, epi = self.tri(xa[i], ya[i], xb[j], yb[j])
                uv = (2 * ca[i][0] + 0.5, 2 * ca[i][1] + 0.5, 2 * cb[j][0] + 0.5, 2 * cb[j][1] + 0.5)
                if abs(epi) > max_epi or gap > max_gap * gap_scale(P[2]) or not zlo <= P[2] <= zhi:
                    if worst is None or abs(epi) < abs(worst[2]):
                        worst = (P, gap, epi, uv)
                    continue
                cost = gap / gap_scale(P[2]) + (NEAR_MM * math.dist(P, last_P) if last_P is not None else 0)
                if best is None or cost < best[0]:
                    best = (cost, P, gap, epi, uv)
        if best is not None:
            return np.array(best[1]), best[2], best[3], best[4], n
        return None, worst[1], worst[2], worst[3], n

    def spot(self, fA, fB):
        xa, ya = undistort([(fA["su"], fA["sv"])], self.S.KA, self.S.dA)
        xb, yb = undistort([(fB["su"], fB["sv"])], self.S.KB, self.S.dB)
        return np.array(self.tri(xa[0], ya[0], xb[0], yb[0])[0])


def _rot(a, v, t):
    """v turned by t about the unit axis a (Rodrigues), 3-tuples."""
    c, s = math.cos(t), math.sin(t)
    k = (a[0] * v[0] + a[1] * v[1] + a[2] * v[2]) * (1 - c)
    return (v[0] * c + (a[1] * v[2] - a[2] * v[1]) * s + a[0] * k,
            v[1] * c + (a[2] * v[0] - a[0] * v[2]) * s + a[1] * k,
            v[2] * c + (a[0] * v[1] - a[1] * v[0]) * s + a[2] * k)


class FastAim:
    """Galvo.angles_for of tools/stereo/galvo.py (same model, same Gauss-Newton steps with the
    same finite differences) in plain floats: ~2.5 ms -> ~0.2 ms on the Pi 4B, where numpy's
    per-call overhead dominates for 3-vectors."""

    def __init__(self, g):
        f = lambda v: tuple(float(c) for c in np.asarray(v, float))   # noqa: E731
        unit = lambda v: f(np.asarray(v, float) / np.linalg.norm(v))  # noqa: E731
        self.lo, self.ld, self.m2 = f(g.lo), f(g.ld), f(g.m2)
        self.n1, self.n2, self.a1, self.a2 = f(g.n1), f(g.n2), unit(g.a1), unit(g.a2)
        self.ml = f(np.asarray(g.m1) - np.asarray(g.lo))                 # M1 - laser origin

    def miss(self, t1, t2, px, py, pz):
        """Galvo.miss: the part of (P - beam origin) across the beam."""
        n1, n2, lo, ld, ml, m2 = _rot(self.a1, self.n1, t1), _rot(self.a2, self.n2, t2), self.lo, self.ld, self.ml, self.m2
        dn = ld[0] * n1[0] + ld[1] * n1[1] + ld[2] * n1[2]
        h = (ml[0] * n1[0] + ml[1] * n1[1] + ml[2] * n1[2]) / dn          # laser hits mirror 1
        p1 = (lo[0] + ld[0] * h, lo[1] + ld[1] * h, lo[2] + ld[2] * h)
        d1 = (ld[0] - 2 * dn * n1[0], ld[1] - 2 * dn * n1[1], ld[2] - 2 * dn * n1[2])
        dn = d1[0] * n2[0] + d1[1] * n2[1] + d1[2] * n2[2]
        h = ((m2[0] - p1[0]) * n2[0] + (m2[1] - p1[1]) * n2[1] + (m2[2] - p1[2]) * n2[2]) / dn
        wx, wy, wz = px - (p1[0] + d1[0] * h), py - (p1[1] + d1[1] * h), pz - (p1[2] + d1[2] * h)
        dx, dy, dz = d1[0] - 2 * dn * n2[0], d1[1] - 2 * dn * n2[1], d1[2] - 2 * dn * n2[2]
        wd = wx * dx + wy * dy + wz * dz
        return wx - wd * dx, wy - wd * dy, wz - wd * dz

    MAX_ANGLE = 0.3       # rad, mirror; the DAC's 0..10 V reach ~0.17

    def angles_for(self, P, guess=(0.0, 0.0)):
        """Mirror angles for P, solved from `guess` (the last angles); nan if there is no usable
        solution. The miss is zero on the whole beam line, so the solver also has solutions with a
        mirror turned ~90 deg (beam backwards or far outside the DAC range); once there, every
        later solve started from them stayed there and the galvo sat at a DAC limit (2026-12-02,
        after a wild coasting prediction). Such a result is solved again from (0, 0)."""
        t = self._solve(P, guess)
        if not (np.all(np.isfinite(t)) and max(abs(t[0]), abs(t[1])) < self.MAX_ANGLE):
            t = self._solve(P, (0.0, 0.0))
            if not (np.all(np.isfinite(t)) and max(abs(t[0]), abs(t[1])) < self.MAX_ANGLE):
                return np.array([math.nan, math.nan])
        return t

    def _solve(self, P, guess):
        px, py, pz = (float(c) for c in P)
        t1, t2 = float(guess[0]), float(guess[1])
        for _ in range(30):
            r = self.miss(t1, t2, px, py, pz)
            ra, rb = self.miss(t1 + 1e-6, t2, px, py, pz), self.miss(t1, t2 + 1e-6, px, py, pz)
            ja = [(ra[i] - r[i]) / 1e-6 for i in range(3)]
            jb = [(rb[i] - r[i]) / 1e-6 for i in range(3)]
            aa = ja[0] * ja[0] + ja[1] * ja[1] + ja[2] * ja[2]           # normal equations of lstsq(J, -r)
            ab = ja[0] * jb[0] + ja[1] * jb[1] + ja[2] * jb[2]
            bb = jb[0] * jb[0] + jb[1] * jb[1] + jb[2] * jb[2]
            ea = -(ja[0] * r[0] + ja[1] * r[1] + ja[2] * r[2])
            eb = -(jb[0] * r[0] + jb[1] * r[1] + jb[2] * r[2])
            det = aa * bb - ab * ab
            if not det or not math.isfinite(det):
                return np.array([math.nan, math.nan])
            s1, s2 = (bb * ea - ab * eb) / det, (aa * eb - ab * ea) / det
            t1, t2 = t1 + s1, t2 + s2
            if max(abs(s1), abs(s2)) < 1e-10:
                break
        return np.array([t1, t2])


class AsyncWriter:
    """Writes to a file from a background thread, so the frame loop never waits for the SD card
    (a write there can block for 100+ ms while the card is busy, e.g. with frame recording)."""

    def __init__(self, write):
        self.write_now, self.q = write, queue.SimpleQueue()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while (item := self.q.get()) is not None:
            self.write_now(item)

    def write(self, item):
        self.q.put(item)

    def close(self):
        self.q.put(None)
        self.th.join()


class TrackGalvo(Galvo):
    """galvo_move.Galvo (same single-update move) whose position file is overwritten in place after each move,
    one fixed-length write instead of a new file each time (~1.5 ms on the Pi 4B), from a
    background thread (AsyncWriter). close() leaves the file as galvo_move writes it."""

    def __init__(self):
        super().__init__()
        self.boot = _boot_id()
        self.pos_fd = os.open(POS_FILE, os.O_WRONLY | os.O_CREAT, 0o644)
        n = self._write((self.x, self.y))
        os.ftruncate(self.pos_fd, n)                  # every record has this length
        self.saver = AsyncWriter(self._write)

    def _write(self, xy):
        return os.pwrite(self.pos_fd, f"{self.boot} {xy[0]:07.4f} {xy[1]:07.4f}\n".encode(), 0)

    def save(self):
        self.saver.write((self.x, self.y))

    def close(self):
        self.saver.close()
        os.close(self.pos_fd)
        super().save()                                # galvo_move's own format again
        super().close()


class Stream:
    """aimcam_crop on this Pi + the Pi 3B's lines (UART and UDP) -> pairs (camera B frame, camera A frame).
    As follow3d.py's Stream; capture = a list to also collect this Pi's own frames (delay test)."""

    def __init__(self, cam, pairer, serial_fd=-1):
        self.cam, self.pairer, self.sfd = cam, pairer, serial_fd
        self.fd = cam.stdout.fileno()
        self.buf = self.sbuf = b""
        self.n_own = self.n_skipped = self.n_serial_bad = 0
        self.capture = None

    def _serial(self):
        try:
            data = os.read(self.sfd, 8192)
        except BlockingIOError:
            return
        *lines, self.sbuf = (self.sbuf + data).split(b"\n")
        if len(self.sbuf) > 1024:
            self.sbuf = b""
        for line in lines:
            body, sep, ck = line.rpartition(b" *")
            x = 0
            for c in body:
                x ^= c
            fr = None
            if sep and ck == b"%02x" % x:
                try:
                    fr = parse_crop(body.decode())
                except ValueError:
                    pass
            if fr is None:
                self.n_serial_bad += bool(line.strip())
                continue
            fr["via"] = "uart"
            self.pairer.add_peer(fr)

    def pairs(self):
        pl = select.poll()
        pl.register(self.fd, select.POLLIN)
        pl.register(self.pairer.sock.fileno(), select.POLLIN)
        if self.sfd >= 0:
            pl.register(self.sfd, select.POLLIN)
        while True:
            ev = dict(pl.poll(1000))
            if self.fd in ev:
                data = os.read(self.fd, 65536)
                if not data:
                    return
                *lines, self.buf = (self.buf + data).split(b"\n")
            else:
                lines = []
            if self.sfd in ev:
                self._serial()
            self.pairer.poll()
            ready = self.pairer.take()
            for line in lines:
                line = line.decode(errors="replace")
                if line.startswith("#"):
                    if not line.startswith("# 2 s"):
                        print(line.rstrip(), file=sys.stderr)
                    else:
                        self.last_stats = line.rstrip()
                    continue
                fr = parse_crop(line)
                if fr is None:
                    continue
                self.n_own += 1
                if self.capture is not None:
                    self.capture.append(fr)
                ready += self.pairer.add_own(fr)
            now = time.monotonic_ns() // 1000
            if ready:
                ready.sort(key=lambda op: op[0]["ts"])
                self.n_skipped += len(ready) - 1
                o, p = ready[-1]
                yield o, p, now
            yield None, None, now


class Commander:
    """Commands to the two aimcam_crop (-C port): camera B over UDP to localhost, camera A (Pi 3B)
    over the UART (its aimcam_crop reads commands from -t) and over UDP."""

    def __init__(self, port, peer_host, sfd):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.port, self.peer, self.sfd = port, peer_host, sfd
        self.last = {"A": 0, "B": 0}
        self.n = {"A": 0, "B": 0}

    def b(self, msg):
        self.s.sendto(msg.encode(), ("127.0.0.1", self.port))
        self.n["B"] += 1

    def a(self, msg):
        if self.sfd >= 0:
            try:
                os.write(self.sfd, (msg + "\n").encode())
            except (BlockingIOError, OSError):
                pass
        try:
            self.s.sendto(msg.encode(), (self.peer, self.port))
        except OSError:
            pass
        self.n["A"] += 1

    def both(self, msg):
        self.a(msg)
        self.b(msg)

    def line(self, cam, seg, r, now):
        if now - self.last[cam] < HINT_US:
            return
        self.last[cam] = now
        (self.a if cam == "A" else self.b)("line %.1f %.1f %.1f %.1f %.1f" % (*seg, r))

    def hint(self, cam, u, v, r, now):
        if now - self.last[cam] < HINT_US:
            return
        self.last[cam] = now
        (self.a if cam == "A" else self.b)(f"hint {u:.1f} {v:.1f} {r:.1f}")


def view_ray(S, cam, u6, v6, z0=300.0, z1=3000.0):
    """The view ray of pixel (u6, v6) (640x400) of camera cam ("A" or "B") as a segment in the other
    camera, 640x400 px, for depths z0..z1 mm along the ray."""
    if cam == "A":
        x, y = stereo.undistort(2 * u6 + 0.5, 2 * v6 + 0.5, S.KA, S.dA)
        d = np.array([float(x), float(y), 1.0])
        P = np.array([d * z0, d * z1])
        _, _, uo, vo = S.project(P)
    else:
        x, y = stereo.undistort(2 * u6 + 0.5, 2 * v6 + 0.5, S.KB, S.dB)
        d = np.array([float(x), float(y), 1.0]) @ S.R.T
        d /= np.linalg.norm(d)
        P = np.array([S.t + d * z0, S.t + d * z1])
        uo, vo, _, _ = S.project(P)
    return ((uo[0] - 0.5) / 2, (vo[0] - 0.5) / 2, (uo[1] - 0.5) / 2, (vo[1] - 0.5) / 2)


class CA3:
    """Constant-acceleration Kalman filter, one per axis (position, speed, acceleration), in plain
    floats (numpy's per-call overhead dominates for 3x3). Time in us, positions in mm.
    q: white-jerk power spectral density, mm^2/s^5; r: measurement variance per axis, mm^2."""

    def __init__(self, q, r):
        self.q, self.r = q, r
        self.n, self.t = 0, None

    def reset(self, t, z):
        self.t, self.n = t, 1
        self.x = [[float(z[i]), 0.0, 0.0] for i in range(3)]
        self.P = [[[self.r[i], 0.0, 0.0], [0.0, 2000.0 ** 2, 0.0], [0.0, 0.0, 3e4 ** 2]] for i in range(3)]

    @staticmethod
    def _pred(x, P, dt, q):
        p, v, a = x
        x2 = [p + v * dt + a * dt * dt / 2, v + a * dt, a]
        # F P F^T + Q, F = [[1, dt, dt^2/2], [0, 1, dt], [0, 0, 1]]
        h = dt * dt / 2
        F = ((1.0, dt, h), (0.0, 1.0, dt), (0.0, 0.0, 1.0))
        FP = [[F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j] for j in range(3)] for i in range(3)]
        d2, d3 = dt * dt, dt * dt * dt
        d4, d5 = d3 * dt, d3 * d2
        Q = ((d5 / 20, d4 / 8, d3 / 6), (d4 / 8, d3 / 3, d2 / 2), (d3 / 6, d2 / 2, dt))
        P2 = [[FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2] + q * Q[i][j] for j in range(3)]
              for i in range(3)]
        return x2, P2

    def predict(self, t):
        dt = (t - self.t) / 1e6
        if dt > 0:
            for i in range(3):
                self.x[i], self.P[i] = self._pred(self.x[i], self.P[i], dt, self.q)
            self.t = t

    def nis(self, z):
        """Normalised innovation squared of z at the current time (call predict first)."""
        return sum((z[i] - self.x[i][0]) ** 2 / (self.P[i][0][0] + self.r[i]) for i in range(3))

    def update(self, z):
        for i in range(3):
            x, P, r = self.x[i], self.P[i], self.r[i]
            S = P[0][0] + r
            K = (P[0][0] / S, P[1][0] / S, P[2][0] / S)
            y = z[i] - x[0]
            self.x[i] = [x[0] + K[0] * y, x[1] + K[1] * y, x[2] + K[2] * y]
            row = P[0][:]
            self.P[i] = [[P[a][b] - K[a] * row[b] for b in range(3)] for a in range(3)]
        self.n += 1

    def at(self, t):
        """Position (and speed) at time t, without changing the filter."""
        dt = (t - self.t) / 1e6
        pos = [x[0] + x[1] * dt + x[2] * dt * dt / 2 for x in self.x]
        vel = [x[1] + x[2] * dt for x in self.x]
        return pos, vel


def fit_ramp(x, y):
    """Grid search for the delay test: the ramp clip((x - D0) / tau, 0, 1) closest to y (least
    squares) over D0 = -2..12 ms in 20 us and tau = 0.1..6 ms in 50 us steps. Returns (sse, D0, tau).
    The error of every (D0, tau) comes from prefix sums over x sorted (the ramp is 0 below D0, 1
    above D0 + tau, linear in between), not from a ramp per grid point: same choice as that (checked
    on 300 random sets, 2026-12-17), ~10x faster (0.4 s -> 0.04 s on the Pi 4B)."""
    o = np.argsort(x, kind="stable")
    xs, ys = np.asarray(x, float)[o], np.asarray(y, float)[o]
    c = lambda a: np.r_[0.0, np.cumsum(a)]            # noqa: E731
    Sy2, S1my2 = c(ys * ys), c((1 - ys) ** 2)
    S1, Sx, Sx2, Sy, Sxy = c(np.ones_like(xs)), c(xs), c(xs * xs), c(ys), c(xs * ys)
    n = len(xs)
    D0s = np.arange(-2000, 12000, 20.0)
    lo = np.searchsorted(xs, D0s, side="right")      # x <= D0: ramp 0
    best = (np.inf, 0, 0)
    for tau in np.arange(100, 6000, 50.0):
        hi = np.maximum(np.searchsorted(xs, D0s + tau, side="left"), lo)   # x >= D0 + tau: ramp 1
        seg = lambda S: S[hi] - S[lo]                 # noqa: E731
        # in between: ((x - D0) / tau - y)^2 = (x^2 - 2 x D0 + D0^2) / tau^2 - 2 (x - D0) y / tau + y^2
        mid = ((seg(Sx2) - 2 * D0s * seg(Sx) + D0s ** 2 * seg(S1)) / tau ** 2
               - 2 * (seg(Sxy) - D0s * seg(Sy)) / tau + seg(Sy2))
        err = Sy2[lo] + (S1my2[n] - S1my2[hi]) + mid
        i = int(np.argmin(err))
        if err[i] < best[0]:
            best = (err[i], D0s[i], tau)
    return best


def delay_test(stream, galvo, cmd, steps=40, step_v=0.1, band_h=80):
    """Command -> spot moving in camera B: returns (D in us, report lines) or (None, report lines)."""
    rep = []
    stream.capture = []
    t_end = time.monotonic() + 3.0
    for o, p, now in stream.pairs():
        good = [f for f in stream.capture if f["sst"] == 0]
        if len(good) >= 8:
            break
        if time.monotonic() > t_end:
            stream.capture = None
            return None, ["delay test: camera B doesn't see the laser spot"]
    sv = float(np.median([f["sv"] for f in good]))
    y0 = int(round(sv - band_h / 2))
    cmd.b(f"band {y0} {band_h}")
    t_end = time.monotonic() + 0.1                           # the band is set within a frame or two
    for o, p, now in stream.pairs():
        if time.monotonic() > t_end:
            break
    stream.capture = []
    x0, yc = galvo.x, galvo.y
    rng = random.Random()
    log, level = [], 0
    t_next = time.monotonic() + 0.03
    for o, p, now in stream.pairs():
        if time.monotonic() < t_next:
            continue
        if len(log) >= steps:
            break
        # a random moment within the frame period, so the steps sample every phase of the frames
        t_busy = time.monotonic() + rng.uniform(0, 0.003)
        while time.monotonic() < t_busy:
            pass
        level ^= 1
        ny = yc + step_v * level
        galvo.dac.set_xy(galvo.x, ny)
        t_cmd = time.monotonic_ns() // 1000
        galvo.y = ny
        log.append(t_cmd)
        t_next = time.monotonic() + rng.uniform(0.014, 0.022)
    t_end = time.monotonic() + 0.03
    for o, p, now in stream.pairs():
        if time.monotonic() > t_end:
            break
    frames, stream.capture = stream.capture, None
    galvo.move(x0, yc)
    galvo.save()
    cmd.b("band auto")

    fr = [f for f in frames if f["sst"] == 0]
    if len(fr) < 50:
        return None, [f"delay test: spot in only {len(fr)} of {len(frames)} frames"]
    ts = np.array([f["ts"] for f in fr], float)
    uv = np.array([(f["su"], f["sv"]) for f in fr])
    xs, ys, moves = [], [], []
    t_cmds = np.array(log, float)
    for i, t in enumerate(t_cmds):
        t_prev = t_cmds[i - 1] if i else t - 15000
        t_after = t_cmds[i + 1] if i + 1 < len(t_cmds) else t + 15000
        before = (ts < t) & (ts > t_prev + 10000)
        after = (ts > t + 10000) & (ts < t_after)
        if before.sum() < 2 or after.sum() < 1:
            continue
        A, B = np.median(uv[before], 0), np.median(uv[after], 0)
        d = B - A
        if np.hypot(*d) < 1.0:
            continue
        moves.append(np.hypot(*d))
        win = (ts > t - 3000) & (ts < min(t + 10000, t_after))
        xs.append(ts[win] - t)
        ys.append(((uv[win] - A) @ d) / (d @ d))
    if len(xs) < 10:
        return None, [f"delay test: only {len(xs)} usable steps"]
    x, y = np.concatenate(xs), np.concatenate(ys)
    sse, D0, tau = fit_ramp(x, y)
    D = D0 + tau / 2
    rms = math.sqrt(sse / len(x))
    rep.append(f"delay test: {len(xs)} steps of {np.median(moves):.1f} px, {len(x)} frames: the spot starts moving "
               f"{D0 / 1000:.2f} ms after the command (frame time), takes {tau / 1000:.2f} ms; "
               f"half-way D = {D / 1000:.2f} ms; fit rms {rms:.3f} of a step")
    if rms > 0.2:
        rep.append("delay test: poor fit (spot noisy or the galvo moved differently), not used")
        return None, rep
    return D, rep


def zero_galvo(stream, galvo, cal, S, span, max_mrad, lo, hi):
    """Re-fit the two galvo offsets from laser spots on a 3x3 grid. Returns (new cal or None, report)."""
    c = 5.0
    codes = [(c + dx, c + dy) for dy in (-span, 0, span) for dx in (-span, 0, span)]
    rows, seen = [], []
    it = stream.pairs()
    t_end = time.monotonic() + 10.0                   # wait for paired frames (background learned, peer running)
    for o, p, now in it:
        if o is not None:
            break
        if time.monotonic() > t_end:
            return None, ["zero: no frames from the Pi 3B within 10 s: is ~/llts/tools/track/aimcam3d_crop.sh running there?"]
    for vx, vy in codes:
        vx, vy = min(max(vx, lo), hi), min(max(vy, lo), hi)
        galvo.move(max(vx - 0.5, 0.0), max(vy - 0.5, 0.0))     # approach from below on both channels
        galvo.move(vx, vy)
        t_ready = time.monotonic_ns() // 1000 + ZERO_SETTLE_US
        t_end = time.monotonic() + ZERO_TIMEOUT_S
        a, b = [], []
        for o, p, now in it:
            if o is not None and o["ts"] > t_ready and o["sst"] == 0 and p["sst"] == 0:
                a.append((p["su"], p["sv"]))
                b.append((o["su"], o["sv"]))
            if len(a) >= ZERO_FRAMES or time.monotonic() > t_end:
                break
        if len(a) < 3:
            rows.append(f"  code {vx:.2f} {vy:.2f}: spot not seen in both cameras ({len(a)} frames)")
            continue
        seen.append((vx, vy, np.median(a, 0), np.median(b, 0)))   # (Pi 3B spot, Pi 4B spot)
    galvo.move(5.0, 5.0)
    if len(seen) < 5:
        return None, rows + [f"zero: spot seen in both cameras for only {len(seen)} codes (need 5): "
                             f"is the laser on and on a surface both cameras see?"]

    res = []
    for vx, vy, mA, mB in seen:                       # camera A = Pi 3B, camera B = Pi 4B
        Pt, gap = S.triangulate(full(mA[0]), full(mA[1]), full(mB[0]), full(mB[1]))
        res.append((vx, vy, Pt.reshape(3), float(np.squeeze(gap))))
    # gap limit 5 mm up to 1 m, scaled by depth beyond (gap_scale): the wall at 2.5 m gave a
    # median of 6 mm (~2 px) and the zero failed every time
    med = float(np.median([r[3] / gap_scale(r[2][2]) for r in res]))
    if med > 5.0:
        return None, rows + [f"zero: the laser spots don't fit the stereo calibration (median ray gap {med:.0f} mm at 1 m): "
                             f"image orientation (aimcam sets hflip = vflip = 0), a moved camera, or the cameras on "
                             f"the wrong Pis; redo the stereo step (calibration.md step 1) if a camera moved"]
    V, P, S_dir = [], [], []
    for vx, vy, Pt, gap in res:
        if gap > 5.0 * gap_scale(Pt[2]):
            rows.append(f"  code {vx:.2f} {vy:.2f}: rays miss by {gap:.1f} mm at {Pt[2]:.0f} mm, spot not used")
            continue
        V.append((vx, vy))
        P.append(Pt)
        S_dir.append((1, 1))
        rows.append(f"  code {vx:.2f} {vy:.2f}: spot at {Pt[0]:6.1f} {Pt[1]:6.1f} {Pt[2]:6.1f} mm (gap {gap:.1f} mm, "
                    f"old calibration misses it by {cal.miss_mm(vx, vy, Pt, (1, 1)):.1f} mm)")
    if len(V) < 5:
        return None, rows + [f"zero: only {len(V)} usable spots (need 5)"]
    V, P, S_dir = np.array(V), np.array(P), np.array(S_dir, float)
    new = gmodel.refit_offset(cal, V, P, S_dir)
    err = np.array([new.miss_mm(*v, p, s) / np.linalg.norm(p - new.g.beam(*new.angles(*v, s))[0]) * 1e3
                    for v, p, s in zip(V, P, S_dir)])            # mrad seen from the galvo
    old = np.array([cal.miss_mm(*v, p, s) for v, p, s in zip(V, P, S_dir)])
    rows.append(f"zero: offsets {cal.offset[0]:.4f} {cal.offset[1]:.4f} V -> {new.offset[0]:.4f} {new.offset[1]:.4f} V "
                f"(mirror order, DAC ch {cal.chan}); spots at {P[:, 2].min():.0f}-{P[:, 2].max():.0f} mm; "
                f"aim error before: median {np.median(old):.1f} mm; after: median {np.median(err):.2f} mrad, "
                f"max {err.max():.2f} mrad")
    if err.max() > max_mrad or np.median(err) > max_mrad / 2:
        return None, rows + [f"zero REJECTED: spot error median {np.median(err):.2f} / max {err.max():.2f} mrad over "
                             f"the limit {max_mrad / 2:g} / {max_mrad:g} (moving surface, reflection, or the galvo model "
                             f"doesn't hold)"]
    return new, rows


def relearn_background(stream, hosts, port, wait_s=0.6):
    """Tell both aimcams (-C port) to learn the background again, then wait until paired frames
    come back from after it. Returns a report line."""
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    t_sent = time.monotonic_ns() // 1000
    for h in hosts:
        for _ in range(3):                                # UDP: send a few times, a repeat just restarts it
            s.sendto(b"bg", (h, port))
    s.close()
    t_ready = t_sent + int((wait_s + 0.3) * 1e6)          # 1 s of background frames + margin
    t_end = time.monotonic() + wait_s + 8.0
    for o, p, now in stream.pairs():
        if o is not None and o["ts"] > t_ready and p["ts"] > 0:
            return f"background learned again in both cameras ({(now - t_sent) / 1e6:.1f} s)"
        if time.monotonic() > t_end:
            return "background: no paired frames after the re-learn (is camera A's aimcam_crop running with -C?)"
    return "background: camera stream ended"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--peer", type=int, default=5005, help="UDP port for camera A's (Pi 3B) frame lines")
    ap.add_argument("--calib", default="calib/galvo-2026-12-14-fast", help="dir with stereo.json and galvo.json, relative to the repo")
    ap.add_argument("--duration", type=float, default=0, help="s of tracking (0 = until stopped)")
    ap.add_argument("--fps", type=float, default=400, help="frame rate of both cameras (aimcam_crop -f; the Pi 3B's script must match)")
    ap.add_argument("--range", default="0,10.0", help="DAC limits, V (default: the DAC's whole 0-10 V range)")
    ap.add_argument("--max-step", type=float, default=0, help="largest DAC change per frame, V (0 = no limit)")
    jump_guard.add_args(ap)
    ap.add_argument("--max-gap", type=float, default=10.0, help="largest distance between the two rays, mm (up to 1 m depth; scaled by depth / 1 m beyond)")
    ap.add_argument("--max-epi", type=float, default=6.0, help="largest epipolar error of a blob pair, px (1280x800)")
    ap.add_argument("--depth", default="200,6000", help="accepted distance from camera A, mm")
    ap.add_argument("--k", type=int, default=5, help="blobs per camera and frame to match (aimcam_crop -k)")
    ap.add_argument("--q", type=float, default=1e10, help="filter: white-jerk PSD, mm^2/s^5")
    ap.add_argument("--meas-mm", default="1,1,3", help="filter: measurement error X,Y,Z (Z = depth), mm, up to 1 m (beyond: X,Y grow with depth, Z with depth^2)")
    ap.add_argument("--lead-ms", type=float, default=None, help="use this D instead of the delay test, ms")
    ap.add_argument("--hold", type=float, default=0.5, help="aim this many frame periods after the command shows")
    ap.add_argument("--no-predict", action="store_true", help="aim at the measured position, like follow3d.py")
    ap.add_argument("--no-delay-test", action="store_true", help="skip the delay test (D = --lead-ms or %g ms)" % DEFAULT_LEAD_MS)
    ap.add_argument("--delay-steps", type=int, default=40)
    ap.add_argument("--delay-only", action="store_true", help="zero, background, delay test, then stop")
    ap.add_argument("--no-hints", action="store_true", help="don't tell the cameras which blob the stereo match chose")
    ap.add_argument("--no-aim", action="store_true", help="never move the galvo (also skips the zero and the delay test)")
    ap.add_argument("--no-zero", action="store_true", help="skip the galvo zero at start, use the calibration's offsets")
    ap.add_argument("--zero-span", type=float, default=1.5, help="zero grid: 5 V +- this, V")
    ap.add_argument("--zero-max-mrad", type=float, default=6.0)
    ap.add_argument("--zero-required", action="store_true", help="stop if the zero fails instead of using the old offsets")
    ap.add_argument("--peer-host", default="192.168.1.94", help="the Pi 3B, for commands")
    ap.add_argument("--ctrl-port", type=int, default=5006, help="aimcam_crop -C port on both Pis")
    ap.add_argument("--serial", default="/dev/ttyAMA0", help="UART for camera A's lines and its commands; '' = UDP only")
    ap.add_argument("--baud", type=int, default=3000000)
    ap.add_argument("--sync-offset-us", type=float, default=SYNC_OFFSET_US)
    ap.add_argument("--no-bg", action="store_true", help="don't learn the background again after the zero")
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    ap.add_argument("--log", default=os.path.expanduser(f"~/runs/follow3d_crop_{stamp}.csv"))
    ap.add_argument("--lines", default=os.path.expanduser(f"~/runs/follow3d_crop_{stamp}_lines.txt"),
                    help="both cameras' frame lines of every pair (camera B, tab, camera A); '' = off")
    ap.add_argument("aimcam", nargs="*", help="options passed to this Pi's aimcam_crop (after --)")
    a = ap.parse_args()
    guard = jump_guard.from_args(a)
    lo, hi = (float(v) for v in a.range.split(","))
    zlo, zhi = (float(v) for v in a.depth.split(","))
    if not 0 <= lo < hi <= 10:
        ap.error("--range must lie within 0..10")
    meas = [float(v) ** 2 for v in a.meas_mm.split(",")]
    period_us = 1e6 / a.fps

    cdir = os.path.join(ROOT, a.calib)
    S = stereo.Stereo.from_json(os.path.join(cdir, "stereo.json"))
    cal = gmodel.Calibration.from_dict(json.load(open(os.path.join(cdir, "galvo.json"))))
    FS = FastStereo(S)
    print(f"calibration {a.calib}: camera B pitch {math.degrees(S.pitch):+.2f} roll {math.degrees(S.roll):+.2f} "
          f"yaw {math.degrees(S.yaw):+.2f} deg; mirrors on DAC ch {cal.chan}, galvo roll {math.degrees(cal.g.roll):+.2f} deg",
          file=sys.stderr)

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)
    cam_args = (["-k", str(a.k), "-C", str(a.ctrl_port), "-O", f"{a.sync_offset_us:g}", "-f", f"{a.fps:g}"] + a.aimcam)
    cam = subprocess.Popen([os.path.join(HERE, "aimcam_crop")] + cam_args, stdout=subprocess.PIPE, bufsize=0)
    if a.no_aim:
        class _Hold:
            def __init__(self):
                self.x, self.y = read_pos()

            def close(self):
                pass
        galvo = _Hold()
    else:
        galvo = TrackGalvo()
    sfd = -1
    if a.serial:
        try:
            sfd = open_port(a.serial, a.baud)
        except OSError as e:
            print(f"UART {a.serial}: {e}; camera A over UDP only", file=sys.stderr)
    stream = Stream(cam, PairerCrop(a.peer), sfd)
    cmd = Commander(a.ctrl_port, a.peer_host, sfd)
    kf = CA3(a.q, meas)
    last_t = np.zeros(2)
    last_s = [0, 0]
    last_P, last_P_t = None, 0
    n_pairs = n_both = n_A = n_B = n_used = n_rej = n_aimed = n_stale = n_outl = n_reset = n_coast_aim = 0
    gaps, epis, misses, leads, bandA, bandB, trkA, trkB = [], [], [], [], [], [], [], []
    t_start = t_print = None
    last = {}
    outliers = 0
    t_agree, turn, n_lines = None, 0, 0     # last agreeing pair (us); whose view ray goes out next
    w_dac = 300.0                             # DAC write duration, us (EMA)
    D = (a.lead_ms * 1000) if a.lead_ms is not None else DEFAULT_LEAD_MS * 1000
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    log_file = open(a.log, "w")
    log = AsyncWriter(log_file.write)
    print(f"log: {a.log}", file=sys.stderr)
    lines_file = open(a.lines, "w") if a.lines else None
    lines = AsyncWriter(lines_file.write) if lines_file else None
    if lines:
        print(f"frame lines: {a.lines}", file=sys.stderr)
    log.write("edge_us,m,seq_4B,ts_4B,seq_3B,nA,nB,uA,vA,uB,vB,X,Y,Z,gap_mm,epi_px,used,dac_x,dac_y,"
              "spot_X,spot_Y,spot_Z,miss_mm,proc_us,lag_us,"
              "yA,hA,yB,hB,trkA,trkB,kX,kY,kZ,kvX,kvY,kvZ,aimX,aimY,aimZ,lead_ms,t_cmd_us\n")
    try:
        if not a.no_aim and not a.no_zero:
            cmd.both("sweep")
            print(f"galvo zero: 3x3 codes at 5 +- {a.zero_span} V; laser on, keep the object out of the beam",
                  file=sys.stderr, flush=True)
            new, rows = zero_galvo(stream, galvo, cal, S, a.zero_span, a.zero_max_mrad, lo, hi)
            for r in rows:
                print(r, file=sys.stderr)
            if new is not None:
                cal = new
                out = os.path.expanduser(f"~/runs/galvo_zero_{datetime.datetime.now():%Y%m%d_%H%M%S}.json")
                try:
                    os.makedirs(os.path.dirname(out), exist_ok=True)
                    json.dump(dict(cal.to_dict(), source=a.calib, note="offsets from the start-up zero of follow3d_crop.py"),
                              open(out, "w"), indent=2)
                    print(f"zero accepted, saved {out}", file=sys.stderr)
                except OSError as e:
                    print(f"zero accepted (not saved: {e})", file=sys.stderr)
            elif a.zero_required:
                print("zero failed and --zero-required: stopping", file=sys.stderr)
                return
            else:
                # the offsets drift (0.2 V = 11 mrad over the evening of 2026-12-02): the last good
                # zero is closer than the calibration's
                zs = sorted(glob.glob(os.path.expanduser("~/runs/galvo_zero_*.json")))
                try:
                    z = json.load(open(zs[-1]))
                    if z.get("source") != a.calib:
                        raise ValueError(f"made with {z.get('source')}")
                    cal.offset = np.array(z["offset_V"], float)
                    print(f"zero FAILED: aiming with the last good zero, {zs[-1]} (offsets {cal.offset[0]:.4f} "
                          f"{cal.offset[1]:.4f} V); see the zero lines above", file=sys.stderr)
                except (IndexError, OSError, KeyError, ValueError) as e:
                    print(f"zero FAILED: aiming with the calibration's offsets (no last zero: {e}); "
                          f"see the zero lines above", file=sys.stderr)
            sys.stderr.flush()
        aim = FastAim(cal.g)
        if not a.no_bg:
            print("new background in both cameras: keep the object out of view for ~1.5 s", file=sys.stderr, flush=True)
            print(relearn_background(stream, ["127.0.0.1", a.peer_host], a.ctrl_port), file=sys.stderr, flush=True)
        if not a.no_aim and not a.no_delay_test and a.lead_ms is None:
            Dm, rows = delay_test(stream, galvo, cmd, a.delay_steps)
            for r in rows:
                print(r, file=sys.stderr)
            if Dm is not None:
                D = Dm
            else:
                print(f"delay test failed: D = {D / 1000:.2f} ms", file=sys.stderr)
        print(f"lead: D {D / 1000:.2f} ms + hold {a.hold:g} x {period_us / 1000:.2f} ms" + (" (prediction off)" if a.no_predict else ""),
              file=sys.stderr, flush=True)
        if a.delay_only:
            return
        cmd.both("track")

        for o, p, now in stream.pairs():
            if t_start is None:
                t_start = t_print = now
                print(f"following in 3D; galvo at {galvo.x:.2f} {galvo.y:.2f}; camera A (Pi 3B) on UDP {a.peer} / UART",
                      file=sys.stderr)
            if o is not None:                  # o = camera B (this Pi), p = camera A (Pi 3B)
                t0 = time.perf_counter()
                if lines:
                    lines.write(f"{o['raw']}\t{p['raw']}\n")
                n_pairs += 1
                fA, fB = p, o
                ca, cb = candidates(fA), candidates(fB)
                n_A += bool(ca) and not cb
                n_B += bool(cb) and not ca
                bandA.append(fA["h"]); bandB.append(fB["h"]); trkA.append(fA["trk"] == 1); trkB.append(fB["trk"] == 1)
                row = dict(P=None, gap=math.nan, epi=math.nan, used=0, spot=None, miss=math.nan, uv=(math.nan,) * 4,
                           aimP=None, lead=math.nan, t_cmd=0)
                t_meas = o["ts"]
                stale = now - t_meas >= MAX_AGE_US
                if ca and cb and stale:
                    n_stale += 1
                elif ca and cb:
                    n_both += 1
                    near = last_P if last_P is not None and now - last_P_t < 300_000 else None
                    P, gap, epi, uv, _ = FS.match(ca, cb, zlo, zhi, a.max_gap, a.max_epi, near)
                    row.update(gap=gap, epi=epi, uv=uv)
                    gaps.append(gap)
                    epis.append(epi)
                    if P is None:
                        n_rej += 1
                    else:
                        row.update(P=P, used=1)
                        n_used += 1
                        last_P, last_P_t = P, now
                        kf.r = meas_at(meas, P[2])
                        # filter: a jump of > 7 sigma (and 30 mm) is an outlier, three in a row restart it
                        if kf.n == 0 or t_meas - kf.t > RESET_US:
                            kf.reset(t_meas, P)
                            n_reset += 1
                            outliers = 0
                        else:
                            kf.predict(t_meas)
                            dz = math.dist(P, [x[0] for x in kf.x])
                            if kf.nis(P) > 50 and dz > 30:
                                outliers += 1
                                n_outl += 1
                                if outliers >= 3:
                                    kf.reset(t_meas, P)
                                    n_reset += 1
                                    outliers = 0
                            else:
                                kf.update(P)
                                outliers = 0
                        # hints: each camera should follow the blob the stereo match chose
                        if not a.no_hints:
                            r = max(fA["tr"], fB["tr"], 6.0)
                            for cam_n, f, (u_full, v_full) in (("A", fA, uv[:2]), ("B", fB, uv[2:])):
                                u6, v6 = (u_full - 0.5) / 2, (v_full - 0.5) / 2
                                if f["trk"] == 0 or math.hypot(f["tu"] - u6, f["tv"] - v6) > max(12.0, 2 * r):
                                    cmd.hint(cam_n, u6, v6, r, now)
                # the cameras follow different things: send one camera the other's view ray
                if row["P"] is not None or not (ca and cb):
                    t_agree = now
                elif not a.no_hints and t_agree is not None and now - t_agree > DISAGREE_US and now - cmd.last["A" if turn else "B"] >= HINT_US:
                    src, f_src, dst, f_dst = ("A", fA, "B", fB) if turn == 0 else ("B", fB, "A", fA)
                    su_, sv_ = (f_src["tu"], f_src["tv"]) if f_src["trk"] else (ca if src == "A" else cb)[0]
                    try:
                        seg = view_ray(S, src, su_, sv_, max(zlo, 300.0), zhi)
                        cmd.line(dst, seg, 10 + max(f_dst["tr"], 6.0), now)
                        n_lines += 1
                    except (ValueError, FloatingPointError):
                        pass
                    turn ^= 1
                    t_agree = now
                elif t_agree is None:
                    t_agree = now
                # aim: at the filter's prediction (also for a few frames without a measurement)
                if kf.n and t_meas - kf.t > RESET_US:
                    kf.n = 0
                if not a.no_aim and kf.n and t_meas - kf.t < COAST_US and not stale:
                    if row["P"] is None:
                        n_coast_aim += 1
                        if not a.no_hints and t_meas - kf.t > 2 * period_us:   # lost in the cameras: hint the prediction
                            Pp, _ = kf.at(t_meas + period_us)
                            uA_, vA_, uB_, vB_ = S.project(np.array(Pp))
                            cmd.hint("A", (float(uA_[0]) - 0.5) / 2, (float(vA_[0]) - 0.5) / 2, 12.0, now)
                            cmd.hint("B", (float(uB_[0]) - 0.5) / 2, (float(vB_[0]) - 0.5) / 2, 12.0, now)
                    t_cmd = time.monotonic_ns() // 1000 + w_dac
                    if a.no_predict or kf.n < 3:
                        Pa = row["P"] if row["P"] is not None else [x[0] for x in kf.x]
                        t_aim = t_meas
                    else:
                        t_aim = t_cmd + D + a.hold * period_us
                        Pa, _ = kf.at(t_aim)
                    # a coasting prediction can leave the room (2026-12-02: 200 mm behind the
                    # cameras): don't aim there
                    if not zlo <= Pa[2] <= zhi:
                        Pa = row["P"] if row["P"] is not None else None
                    tt = aim.angles_for(Pa, guess=last_t) if Pa is not None else np.array([math.nan, math.nan])
                    if np.all(np.isfinite(tt)):            # no usable solution: leave the galvo where it is
                        cur = (galvo.x, galvo.y)
                        V = cal.codes(*tt, last_s)
                        for _ in range(2):
                            s_ = [int(np.sign(V[c] - cur[c])) or last_s[c] for c in (0, 1)]
                            V = cal.codes(*tt, s_)
                        tx, ty = min(max(V[0], lo), hi), min(max(V[1], lo), hi)
                        if guard is not None:          # flip-flop between far-apart targets: slow down
                            ne = guard.n_engaged
                            tx, ty = guard(tx, ty, galvo.x, galvo.y, time.monotonic_ns() // 1000)
                            if guard.n_engaged != ne:
                                print("jump guard: aim flip-flops between far-apart targets, galvo slowed "
                                      "to %g V/s" % (guard.slew_v_us * 1e6), file=sys.stderr, flush=True)
                        step = max(abs(tx - galvo.x), abs(ty - galvo.y))
                        if a.max_step > 0 and step > a.max_step:
                            k = a.max_step / step
                            tx, ty = galvo.x + (tx - galvo.x) * k, galvo.y + (ty - galvo.y) * k
                        if step > 0.002 and np.all(np.isfinite([tx, ty])):
                            last_s = [int(np.sign(tx - galvo.x)) or last_s[0], int(np.sign(ty - galvo.y)) or last_s[1]]
                            tw = time.monotonic_ns() // 1000
                            galvo.move(tx, ty)
                            t_done = time.monotonic_ns() // 1000
                            w_dac = 0.9 * w_dac + 0.1 * (t_done - tw)
                            n_aimed += 1
                            row.update(aimP=Pa, lead=(t_aim - t_meas) / 1000, t_cmd=t_done)
                            leads.append((t_aim - t_meas) / 1000)
                    if np.all(np.isfinite(tt)):
                        last_t = tt
                if fA["sst"] == 0 and fB["sst"] == 0 and not stale:
                    Q = FS.spot(fA, fB)
                    row["spot"] = Q
                    if row["P"] is not None:
                        row["miss"] = float(np.linalg.norm(Q - row["P"]))
                        misses.append(row["miss"])
                P, Q, uv = row["P"], row["spot"], row["uv"]
                f3 = lambda v: "nan,nan,nan" if v is None else f"{v[0]:.1f},{v[1]:.1f},{v[2]:.1f}"   # noqa: E731
                kx = [x[0] for x in kf.x] if kf.n else None
                kv = [x[1] for x in kf.x] if kf.n else None
                log.write(f"{o['edge']},{o['m']},{o['seq']},{o['ts']},{p['seq']},{len(ca)},{len(cb)},"
                          f"{uv[0]:.2f},{uv[1]:.2f},{uv[2]:.2f},{uv[3]:.2f},{f3(P)},{row['gap']:.2f},{row['epi']:.2f},"
                          f"{row['used']},{galvo.x:.4f},{galvo.y:.4f},{f3(Q)},{row['miss']:.1f},"
                          f"{int((time.perf_counter() - t0) * 1e6)},{now - o['ts']},"
                          f"{fA['y0']},{fA['h']},{fB['y0']},{fB['h']},{fA['trk']},{fB['trk']},{f3(kx)},{f3(kv)},"
                          f"{f3(row['aimP'])},{row['lead']:.2f},{row['t_cmd']}\n")
                last = row

            if now - t_print > 500000:
                t_print = now
                if last.get("P") is not None:
                    P = last["P"]
                    sp = math.hypot(*[x[1] for x in kf.x]) / 1000 if kf.n else 0
                    obj = (f"object {P[0]:6.0f} {P[1]:6.0f} {P[2]:6.0f} mm  {sp:4.1f} m/s  gap {last['gap']:4.1f} mm  "
                           f"epi {last['epi']:+5.1f} px")
                elif not math.isnan(last.get("gap", math.nan)):
                    obj = f"object -- no blob pair agrees (best gap {last['gap']:.0f} mm) --          "
                else:
                    obj = "object -- not in both cameras --                          "
                miss = f"  miss {last['miss']:5.0f} mm" if not math.isnan(last.get("miss", math.nan)) else ""
                lead = f"  lead {last['lead']:4.1f} ms" if not math.isnan(last.get("lead", math.nan)) else ""
                bands = f"  bands A {bandA[-1]} B {bandB[-1]} rows" if bandA else ""
                print(f"{obj}  dac {galvo.x:5.2f} {galvo.y:5.2f}  pairs {n_pairs}{bands}{lead}{miss}", file=sys.stderr, flush=True)
            if a.duration and now - t_start > a.duration * 1e6:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cam.terminate()
        if not a.no_aim:
            try:
                galvo.move(5.0, 5.0)
            except Exception as e:  # noqa: BLE001
                print(f"could not park the galvo: {e}", file=sys.stderr)
        galvo.close()
        log.close()
        log_file.close()
        if lines:
            lines.close()
            lines_file.close()
        cam.wait()
        if sfd >= 0:
            os.close(sfd)
    med = lambda v: f"{sorted(v)[len(v) // 2]:.1f}" if v else "-"   # noqa: E731
    print(f"{n_pairs} pairs: blobs in both {n_both}, only A {n_A}, only B {n_B}; used {n_used}, no pair agreed {n_rej}, "
          f"skipped as late {n_stale}, skipped for a newer pair {stream.n_skipped}; camera A frames first over "
          f"{', '.join(f'{k} {v}' for k, v in stream.pairer.n_via.items()) or '-'} (UART lines damaged {stream.n_serial_bad}); "
          f"galvo moves {n_aimed} ({n_coast_aim} from the prediction alone); filter restarts {n_reset}, outliers {n_outl}; "
          f"hints A {cmd.n['A']} B {cmd.n['B']} (view rays {n_lines}); median band A {med(bandA)} B {med(bandB)} rows, "
          f"target followed A {np.mean(trkA) if trkA else 0:.0%} B {np.mean(trkB) if trkB else 0:.0%}; "
          f"median lead {med(leads)} ms; median ray gap {med(gaps)} mm, median |epipolar| {med([abs(e) for e in epis])} px, "
          f"median spot-object distance {med(misses)} mm; galvo left at {galvo.x:.2f} {galvo.y:.2f}; log {a.log}",
          file=sys.stderr)
    print(guard.summary() if guard is not None else "jump guard off (--no-jump-guard)", file=sys.stderr)


if __name__ == "__main__":
    main()
