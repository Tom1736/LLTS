#!/usr/bin/env python3
"""Stereo aiming: find the dark object in both cameras, triangulate it, aim the galvo at it in 3D.
Runs on the Pi 4B.

Cameras: this Pi (camera B, right) runs ./aimcam itself; the Pi 3B (camera A, left, the
calibration's reference) runs  aimcam -T -k 5 -C 5006 -t /dev/ttyAMA0 -u <Pi 4B>:PORT
(~/runs/aimcam3d.sh) and its frame lines are paired with this Pi's frames (stereo_pair.py; both
cameras locked to the shared pulse, so a pair is the same moment). The lines come over the UART
link between the Pis (--serial, 3 Mbaud, ~0.7 ms) and over WiFi (UDP, a few ms, spikes of tens of
ms); whichever copy arrives first is used. Both use track.c's detector (-T) unless --aimcam-detector is given.

Calibration (docs/calibration.md, calib/<name>/, from tools/stereo/):
  stereo.json  camera B's rotation against the CAD + intrinsics  -> triangulate (tools/stereo/stereo.py)
  galvo.json   per mirror gain, offset, hysteresis, the galvo roll -> DAC volts for a 3D point
               (tools/stereo/galvo.py: two-mirror model, CAD positions)
aimcam works at 640x400 (2x skipping); the calibration is in 1280x800 pixels: u_full = 2 u + 0.5.

1. Galvo zero at every start (the laser may sit differently after it was taken out):
   the galvo visits a 3x3 grid of codes, each approached from below (known hysteresis side), and
   the laser spot is found in both cameras and triangulated. The two galvo offsets are re-fitted
   from these spots (galvo.refit_offset, step 3 of calibration.md); gains, hysteresis, roll and
   the stereo stay. Accepted if every spot is explained to within --zero-max-mrad, otherwise the
   calibration's offsets are kept (or the script stops, with --zero-required). If the spots
   don't fit the stereo calibration at all, the zero says so (image orientation, a moved camera).
   The spots should
   lie on the working surface: on a single wall only the beam's angle is fitted, so a parallel
   shift of the re-seated laser stays (a few mm), see docs/test-reports/calibration-2026-11-30.md.
   Then both cameras learn their background again (aimcam -C: a "bg" command over UDP), with the
   galvo parked at the centre, so the background matches the scene the tracking will see.
2. Tracking: aimcam reports the K darkest blobs per frame in each camera (-k). Every A x B
   combination is triangulated and the pair whose rays meet best (smallest gap, depth in
   --depth, near the last position) is the object; a blob seen in only one camera (a hand, a
   shadow) can't make a consistent pair and drops out.
3. Aim: galvo codes for the point (hysteresis side from the move itself), clamped to --range,
   at most --max-step V per frame.
The laser spot, when both cameras see it, is triangulated too and the 3D distance to the object is
printed as "miss" (the spot lands on the object's surface or behind it).

Laser safety: the beam scans the zero grid at start and then follows the object, so keep faces
out of the area the galvo can reach.

usage: follow3d.py [--peer PORT] [--calib calib/galvo-2026-12-14-fast] [--duration S]
                   [--range LO,HI] [--max-step V] [--max-gap MM] [--max-epi PX] [--depth LO,HI] [--k K]
                   [--no-aim] [--no-zero] [--zero-span V] [--zero-max-mrad R] [--zero-required]
                   [--no-bg] [--peer-host IP] [--ctrl-port PORT] [--serial TTY] [--baud B]
                   [--log file.csv] [--record DIR | --no-record] [--aimcam-detector] [-- aimcam options]
"""
import argparse
import datetime
import json
import math
import os
import queue
import select
import signal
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
import galvo as gmodel  # noqa: E402  (tools/stereo/galvo.py, the two-mirror model)
import stereo  # noqa: E402

MAX_AGE_US = 60_000          # don't aim from (or even match) a pair whose own frame is older than this
UNDIST_ITERS = 10            # fixed-point undistortion; converges well within this for the OV9281 lens
NEAR_MM = 0.05               # cost per mm of distance from the last position, in mm of ray gap
ZERO_SETTLE_US = 30_000      # after a zero move: frames exposed earlier than this don't count
ZERO_FRAMES = 6              # spot measurements per zero code
ZERO_TIMEOUT_S = 1.5
# Camera B's (this Pi's) frames started 160 us after camera A's although the sync loops both read
# ~0 (camera/driver latency); measured optically with sync_check.py, 2026-12-01 (two horizontal
# sweeps +166 / +159 us, a vertical one +96 us). aimcam -O shifts this Pi's sync target by it.
SYNC_OFFSET_US = -160.0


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


def match(S, ca, cb, zlo, zhi, max_gap, max_epi, last_P):
    """Best A x B blob pair: rays that meet (epipolar error and gap), depth in range, near the
    last position. Returns (P or None, gap, epi, (uA, vA, uB, vB), n_tried); P is None when no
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
    cost = gap + (NEAR_MM * np.linalg.norm(P - last_P, axis=1) if last_P is not None else 0)
    bad = (np.abs(epi) > max_epi) | (gap > max_gap) | (P[:, 2] < zlo) | (P[:, 2] > zhi)
    i = int(np.argmin(np.where(bad, np.inf, cost)))
    ok = not bad[i]
    if not ok:
        i = int(np.argmin(np.abs(epi)))               # report the closest one anyway, unused
    return (P[i] if ok else None), float(gap[i]), float(epi[i]), (uA[i], vA[i], uB[i], vB[i]), len(gap)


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

    def angles_for(self, P, guess=(0.0, 0.0)):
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
    """aimcam on this Pi + the peer's UDP lines -> pairs (camera B frame, camera A frame).

    Waits on both at once, so a pair is complete the moment its later half arrives (camera A's
    line usually comes after this Pi's own frame; reading the socket only with the next own
    frame cost up to a frame period). When several pairs are ready at once only the newest is
    used; the older ones are counted in n_skipped."""

    def __init__(self, cam, pairer, serial_fd=-1):
        self.cam, self.pairer, self.sfd = cam, pairer, serial_fd
        self.fd = cam.stdout.fileno()
        self.buf = self.sbuf = b""
        self.n_own = self.n_skipped = self.n_serial_bad = 0

    def _serial(self):
        """Camera A's lines from the UART (aimcam -t): "<frame line> *XX", XX = XOR checksum."""
        try:
            data = os.read(self.sfd, 4096)
        except BlockingIOError:
            return
        *lines, self.sbuf = (self.sbuf + data).split(b"\n")
        if len(self.sbuf) > 1024:                     # no newline for that long: noise
            self.sbuf = b""
        for line in lines:
            body, sep, ck = line.rpartition(b" *")
            x = 0
            for c in body:
                x ^= c
            fr = None
            if sep and ck == b"%02x" % x:
                try:
                    fr = parse_line(body.decode())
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
                    return                            # aimcam ended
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
                    print(line.rstrip(), file=sys.stderr)
                    continue
                fr = parse_line(line)
                if fr is None:
                    continue
                self.n_own += 1
                ready += self.pairer.add_own(fr)
            now = time.monotonic_ns() // 1000
            if ready:
                ready.sort(key=lambda op: op[0]["ts"])
                self.n_skipped += len(ready) - 1
                o, p = ready[-1]
                yield o, p, now
            yield None, None, now                     # time went by (for timeouts)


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
            return None, ["zero: no frames from the Pi 3B within 10 s: is ~/runs/aimcam3d.sh running there?"]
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
    med = float(np.median([r[3] for r in res]))
    if med > 5.0:
        return None, rows + [f"zero: the laser spots don't fit the stereo calibration (median ray gap {med:.0f} mm): "
                             f"image orientation (aimcam sets hflip = vflip = 0), a moved camera, or the cameras on "
                             f"the wrong Pis; redo the stereo step (calibration.md step 1) if a camera moved"]
    V, P, S_dir = [], [], []
    for vx, vy, Pt, gap in res:
        if gap > 5.0:
            rows.append(f"  code {vx:.2f} {vy:.2f}: rays miss by {gap:.1f} mm, spot not used")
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


def relearn_background(stream, hosts, port, wait_s=1.0):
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
            return "background: no paired frames after the re-learn (is camera A running with -C?)"
    return "background: camera stream ended"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--peer", type=int, default=5005, help="UDP port for camera A's (Pi 3B) frame lines")
    ap.add_argument("--calib", default="calib/galvo-2026-12-14-fast", help="dir with stereo.json and galvo.json, relative to the repo")
    ap.add_argument("--duration", type=float, default=0, help="s of tracking (0 = until stopped)")
    ap.add_argument("--range", default="0,10.0", help="DAC limits, V (default: the DAC's whole 0-10 V range)")
    ap.add_argument("--max-step", type=float, default=1.0, help="largest DAC change per frame, V")
    ap.add_argument("--max-gap", type=float, default=10.0, help="largest distance between the two rays, mm")
    ap.add_argument("--max-epi", type=float, default=6.0,
                    help="largest epipolar error of a blob pair, px (1280x800); laser spots give ~1, a 3D object a few")
    ap.add_argument("--depth", default="200,6000", help="accepted distance from camera A, mm")
    ap.add_argument("--k", type=int, default=5, help="blobs per camera and frame to match (aimcam -k)")
    ap.add_argument("--no-aim", action="store_true", help="never move the galvo (also skips the zero)")
    ap.add_argument("--no-zero", action="store_true", help="skip the galvo zero at start, use the calibration's offsets")
    ap.add_argument("--zero-span", type=float, default=1.5, help="zero grid: 5 V +- this, V")
    ap.add_argument("--zero-max-mrad", type=float, default=6.0,
                    help="largest accepted spot error after the zero, mrad seen from the galvo (median must be under half)")
    ap.add_argument("--zero-required", action="store_true", help="stop if the zero fails instead of using the old offsets")
    ap.add_argument("--peer-host", default="192.168.1.94", help="the Pi 3B, for the background command")
    ap.add_argument("--ctrl-port", type=int, default=5006, help="aimcam -C port on both Pis")
    ap.add_argument("--serial", default="/dev/ttyAMA0", help="UART for camera A's lines (aimcam -t); '' = UDP only")
    ap.add_argument("--baud", type=int, default=3000000, help="UART baud rate, as aimcam -B")
    ap.add_argument("--sync-offset-us", type=float, default=SYNC_OFFSET_US,
                    help="this Pi's frame sync target shift, us (aimcam -O; measured with sync_check.py)")
    ap.add_argument("--no-bg", action="store_true", help="don't learn the background again after the zero")
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    ap.add_argument("--record", default=os.path.expanduser(f"~/runs/frames_{stamp}_B"),
                    help="aimcam -W: every frame that differs from the background goes here (default: a new dir per run)")
    ap.add_argument("--no-record", action="store_true", help="don't record frames")
    ap.add_argument("--log", default=os.path.expanduser(f"~/runs/follow3d_{stamp}.csv"),
                    help="per-pair log (default: a new file in ~/runs for every run)")
    ap.add_argument("--aimcam-detector", action="store_true", help="aimcam's shape checks instead of track.c's (-T)")
    ap.add_argument("aimcam", nargs="*", help="options passed to this Pi's aimcam (after --)")
    a = ap.parse_args()
    lo, hi = (float(v) for v in a.range.split(","))
    zlo, zhi = (float(v) for v in a.depth.split(","))
    if not 0 <= lo < hi <= 10:
        ap.error("--range must lie within 0..10")

    cdir = os.path.join(ROOT, a.calib)
    S = stereo.Stereo.from_json(os.path.join(cdir, "stereo.json"))
    cal = gmodel.Calibration.from_dict(json.load(open(os.path.join(cdir, "galvo.json"))))
    print(f"calibration {a.calib}: camera B pitch {math.degrees(S.pitch):+.2f} roll {math.degrees(S.roll):+.2f} "
          f"yaw {math.degrees(S.yaw):+.2f} deg; mirrors on DAC ch {cal.chan}, galvo roll {math.degrees(cal.g.roll):+.2f} deg",
          file=sys.stderr)

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)
    cam_args = (([] if a.aimcam_detector else ["-T"]) + ["-k", str(a.k), "-C", str(a.ctrl_port)]
                + ["-O", f"{a.sync_offset_us:g}"] + ([] if a.no_record else ["-W", a.record]) + a.aimcam)
    cam = subprocess.Popen([os.path.join(HERE, "aimcam")] + cam_args, stdout=subprocess.PIPE, bufsize=0)
    if a.no_aim:
        class _Hold:                        # galvo stays where it is; nothing is written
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
    stream = Stream(cam, Pairer(a.peer), sfd)
    last_t = np.zeros(2)                    # mirror angles of the last aim, start of the next solve
    last_s = [0, 0]                         # last move direction per DAC channel (hysteresis)
    last_P, last_P_t = None, 0
    n_pairs = n_both = n_A = n_B = n_used = n_rej = n_aimed = n_stale = 0
    gaps, epis, misses = [], [], []
    t_start = t_print = None
    last = {}
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    log_file = open(a.log, "w")
    log = AsyncWriter(log_file.write)          # the CSV is written off the frame loop
    print(f"log: {a.log}", file=sys.stderr)
    if not a.no_record:
        print(f"recording changed frames (camera B) to {a.record}", file=sys.stderr)
    log.write("edge_us,m,seq_4B,ts_4B,seq_3B,nA,nB,uA,vA,uB,vB,X,Y,Z,gap_mm,epi_px,used,dac_x,dac_y,"
              "spot_X,spot_Y,spot_Z,miss_mm,proc_us,lag_us\n")
    try:
        if not a.no_aim and not a.no_zero:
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
                    json.dump(dict(cal.to_dict(), source=a.calib, note="offsets from the start-up zero of follow3d.py"),
                              open(out, "w"), indent=2)
                    print(f"zero accepted, saved {out}", file=sys.stderr)
                except OSError as e:
                    print(f"zero accepted (not saved: {e})", file=sys.stderr)
            elif a.zero_required:
                print("zero failed and --zero-required: stopping", file=sys.stderr)
                return
            else:
                print("zero failed: aiming with the calibration's offsets", file=sys.stderr)
            sys.stderr.flush()
        aim = FastAim(cal.g)                      # after the zero: cal may be the re-fitted one
        if not a.no_bg:
            # galvo parked at the centre (end of the zero) and the scene as it will be while tracking:
            # this background replaces the one aimcam learned at its start
            print("new background in both cameras: keep the object out of view for ~1.5 s", file=sys.stderr, flush=True)
            print(relearn_background(stream, ["127.0.0.1", a.peer_host], a.ctrl_port), file=sys.stderr, flush=True)

        for o, p, now in stream.pairs():
            if t_start is None:
                t_start = t_print = now
                print(f"following in 3D; galvo at {galvo.x:.2f} {galvo.y:.2f}; camera A (Pi 3B) on UDP {a.peer}",
                      file=sys.stderr)
            if o is not None:                      # o = camera B (this Pi), p = camera A (Pi 3B)
                t0 = time.perf_counter()
                n_pairs += 1
                fA, fB = p, o
                ca, cb = candidates(fA), candidates(fB)
                n_A += bool(ca) and not cb
                n_B += bool(cb) and not ca
                row = dict(P=None, gap=math.nan, epi=math.nan, used=0, spot=None, miss=math.nan, uv=(math.nan,) * 4)
                stale = now - o["ts"] >= MAX_AGE_US        # behind: skip the work so the backlog drains
                if ca and cb and stale:
                    n_stale += 1
                elif ca and cb:
                    n_both += 1
                    near = last_P if last_P is not None and now - last_P_t < 300_000 else None
                    P, gap, epi, uv, _ = match(S, ca, cb, zlo, zhi, a.max_gap, a.max_epi, near)
                    row.update(gap=gap, epi=epi, uv=uv)
                    gaps.append(gap)
                    epis.append(epi)
                    if P is None:
                        n_rej += 1
                    else:
                        row.update(P=P, used=1)
                        n_used += 1
                        last_P, last_P_t = P, now
                        if not a.no_aim and now - o["ts"] < MAX_AGE_US:
                            t = aim.angles_for(P, guess=last_t)
                            cur = (galvo.x, galvo.y)
                            V = cal.codes(*t, last_s)
                            for _ in range(2):              # direction of this move decides the hysteresis side
                                s = [int(np.sign(V[c] - cur[c])) or last_s[c] for c in (0, 1)]
                                V = cal.codes(*t, s)
                            tx, ty = min(max(V[0], lo), hi), min(max(V[1], lo), hi)
                            step = max(abs(tx - galvo.x), abs(ty - galvo.y))
                            if step > a.max_step:
                                k = a.max_step / step
                                tx, ty = galvo.x + (tx - galvo.x) * k, galvo.y + (ty - galvo.y) * k
                            if step > 0.002:
                                last_s = [int(np.sign(tx - galvo.x)) or last_s[0], int(np.sign(ty - galvo.y)) or last_s[1]]
                                galvo.move(tx, ty)
                                n_aimed += 1
                            if np.all(np.isfinite(t)):
                                last_t = t
                if fA["sst"] == 0 and fB["sst"] == 0 and not stale:
                    Q, _ = S.triangulate(full(fA["su"]), full(fA["sv"]), full(fB["su"]), full(fB["sv"]))
                    Q = Q.reshape(3)
                    row["spot"] = Q
                    if row["P"] is not None:
                        row["miss"] = float(np.linalg.norm(Q - row["P"]))
                        misses.append(row["miss"])
                P, Q, uv = row["P"], row["spot"], row["uv"]
                f3 = lambda v: "nan,nan,nan" if v is None else f"{v[0]:.1f},{v[1]:.1f},{v[2]:.1f}"   # noqa: E731
                log.write(f"{o['edge']},{o['m']},{o['seq']},{o['ts']},{p['seq']},{len(ca)},{len(cb)},"
                          f"{uv[0]:.2f},{uv[1]:.2f},{uv[2]:.2f},{uv[3]:.2f},{f3(P)},{row['gap']:.2f},{row['epi']:.2f},"
                          f"{row['used']},{galvo.x:.4f},{galvo.y:.4f},{f3(Q)},{row['miss']:.1f},"
                          f"{int((time.perf_counter() - t0) * 1e6)},{now - o['ts']}\n")
                last = row

            if now - t_print > 500000:
                t_print = now
                if last.get("P") is not None:
                    P = last["P"]
                    obj = f"object {P[0]:6.0f} {P[1]:6.0f} {P[2]:6.0f} mm  gap {last['gap']:4.1f} mm  epi {last['epi']:+5.1f} px"
                elif not math.isnan(last.get("gap", math.nan)):
                    obj = f"object -- no blob pair agrees (best gap {last['gap']:.0f} mm) --      "
                else:
                    obj = "object -- not in both cameras --                      "
                miss = f"  miss {last['miss']:5.0f} mm" if not math.isnan(last.get("miss", math.nan)) else ""
                print(f"{obj}  dac {galvo.x:5.2f} {galvo.y:5.2f}  pairs {n_pairs}{miss}", file=sys.stderr, flush=True)
            if a.duration and now - t_start > a.duration * 1e6:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cam.terminate()                                  # aimcam stops; it writes out its recording queue
        if not a.no_aim:
            try:
                galvo.move(5.0, 5.0)                     # park at the centre
            except Exception as e:                       # noqa: BLE001  (still close the DAC)
                print(f"could not park the galvo: {e}", file=sys.stderr)
        galvo.close()
        log.close()
        log_file.close()
        try:
            rest = cam.stdout.read() or b""              # until aimcam has exited
        except (OSError, ValueError):
            rest = b""
        cam.wait()
        for line in rest.decode(errors="replace").splitlines():
            if line.startswith("# recorded"):
                print(line, file=sys.stderr)
    med = lambda v: f"{sorted(v)[len(v) // 2]:.1f}" if v else "-"   # noqa: E731
    print(f"{n_pairs} pairs: blobs in both {n_both}, only A {n_A}, only B {n_B}; used {n_used}, no pair agreed {n_rej}, skipped as late {n_stale}, "
          f"skipped for a newer pair {stream.n_skipped}; camera A frames first over "
          f"{', '.join(f'{k} {v}' for k, v in stream.pairer.n_via.items()) or '-'} "
          f"(UART lines damaged {stream.n_serial_bad}); "
          f"galvo moves {n_aimed}; median ray gap {med(gaps)} mm, median |epipolar| {med([abs(e) for e in epis])} px, "
          f"median spot-object distance {med(misses)} mm; galvo left at {galvo.x:.2f} {galvo.y:.2f}; log {a.log}",
          file=sys.stderr)


if __name__ == "__main__":
    main()
