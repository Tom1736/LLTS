#!/usr/bin/env python3
"""Dual-rate stereo aiming (plan.md): camera A at full resolution switching between a fast band and
slow whole frames, camera B a fast cropping camera. Runs on the Pi 4B. follow3d_crop.py (both
cameras banded at 400 fps) stays as it is.

Cameras (since 2026-12-08 camera A runs here and camera B on the Pi 3B):
  A  this Pi, acam (started here; the stereo calibration's camera B): 1280x800 mode. While it
     follows the object, a band at 1 ms exposure and ~805 fps around its own prediction; after 2
     misses in a row, and for acquisition, whole frames at 100 fps and 3.1 ms exposure (search
     from the "pred" this program sends, grown until the next frame), back to the band once found.
     Discards frames it has no time for. Not phase locked; the pulse timestamps its frames, and
     they give this Pi's clock its reference edges.
  B  Pi 3B, fastcam (~/llts/tools/track/fastcam.sh there; the calibration's camera A): bands at
     300 fps (--fps; 400 leaves the Pi 3B no headroom), phase locked to the pulse, search window in the band around its own prediction,
     grown until the next frame; idle during acquisition. Lines over the UART (and UDP, backup),
     put on this Pi's clock through the reference pulse.
  Both keep their background up to date all the time (det3.h); there is no frozen background.
Fusion (dual_core.py): one EKF in 3D (the calibration's camera A frame, as the galvo calibration)
  fed by each camera's view ray at that frame's own time, the modes TRACK / ACQUIRE / CONFIRM, and
  the commands to the cameras. lost_runs (20) camera B frames in a row, or --a-lost-ms (60) without
  an accepted camera A measurement, switch to acquisition.
Aim: predict at command completion + D + hold x --aim-us. During tracking the camera wait
  also wakes on the next aim deadline, even when neither camera has a frame. The delay test runs on camera B (the band
  camera, on the Pi 3B; its frames mapped onto this clock), the galvo zero pairs camera A's spot
  (whole SLOW frames while "spot 1") with camera B's newest spot; both and the background re-learn
  at start are follow3d_crop.py's.

Laser: switched on GPIO 26 (--laser-gpio; high = on, docs/hardware-setup.md). It is on only for
the galvo zero and the delay test at start, and while something is tracked: TRACK, the filter
ready and the galvo following it (on after 2 aims in a row, so the galvo has reached the object
first). Off at once when the track ends, coasts too long or isn't ready, during acquisition and
the background re-learn, with --no-aim, and on every exit (the pin goes low and back to an input;
start_dual.sh also forces it low when it stops the Pi 4B's programs).
--laser-always-on (the default since 2026-12-14; --laser-switched for the rules above): on from the
start to the exit, whatever the tracker does (acquisition, background re-learn, lost track, --no-aim
included); only the exit turns it off. Both cameras then run with -K: pixels more than 1.5x their
background stay out of it and a dot parked in view during the learn is cut out, so the dot never
becomes part of the background and leaves no dark "ghost" blob when it moves on (start_dual.sh
starts fastcam with -K).

Laser safety: the beam scans the zero grid and the delay steps at start and then follows the
object, so keep faces out of the area the galvo can reach.

usage: follow3d_dual.py [--fps 300] [--q MM2_S5] [--lost-runs 20] [--a-lost-ms 60] [--lead-ms D | --no-delay-test]
                        [--aim-us 1500] [--remote-offset-us 0] [--snap [FILE]] [follow3d_crop.py's options] [-- acam options]
"""
import argparse
import collections
import datetime
import glob
import json
import math
import os
import select
import signal
import socket
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..", "..")
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
sys.path.insert(0, os.path.join(HERE, "..", "stereo"))
import numpy as np  # noqa: E402
import jump_guard  # noqa: E402
import dual_core as dc  # noqa: E402
from follow3d_crop import (ZERO_FRAMES, ZERO_SETTLE_US, ZERO_TIMEOUT_S, AsyncWriter, Commander, FastAim,  # noqa: E402
                           TrackGalvo, delay_test, full, relearn_background, zero_galvo)
from galvo_move import read_pos  # noqa: E402
from uart_check import open_port  # noqa: E402
import galvo as gmodel  # noqa: E402
import gp8403  # noqa: E402
import recal  # noqa: E402
import stereo  # noqa: E402

COAST_US = 30_000
DEFAULT_LEAD_MS = 2.5
LASER_GPIO = 26              # laser switch: high = on (docs/hardware-setup.md, tools/dac/laser_blink.py)
NO_FRAME = {"ts": 0, "sst": 1, "su": -1.0, "sv": -1.0}


class Laser:
    """The laser's switch on a GPIO (gp8403.Marker: direct /dev/gpiomem writes, no sudo, set low before
    it becomes an output). Starts off; close() turns it off and the pin back to an input. pin < 0: no
    switch (nothing is written; the laser is as wired). always: on at once and kept on; set() can't
    turn it off, only close() does."""

    def __init__(self, pin, always=False):
        self.pin = pin
        self.m = gp8403.make_marker(pin)
        self.on = False
        self.always = False
        self.n_on, self.s_on, self.t_on = 0, 0.0, None
        if always:
            self.set(True)
            self.always = True

    def set(self, on):
        on = bool(on) or self.always
        if on == self.on:
            return
        self.m.set(on)
        self.on = on
        now = time.monotonic()
        if on:
            self.n_on += 1
            self.t_on = now
        else:
            self.s_on += now - self.t_on

    def close(self):
        try:
            self.m.set(False)                                    # off whatever self.on says
            if self.on:
                self.s_on += time.monotonic() - self.t_on
            self.on = False
        finally:
            self.m.close()

    def summary(self):
        if self.pin < 0:
            return "not switched (no --laser-gpio)"
        if self.always:
            return f"always on (--laser-always-on), {self.s_on:.1f} s"
        return f"switched on {self.n_on} times, {self.s_on:.1f} s on in all"


def _exit(signum, frame):
    raise SystemExit(128 + signum)


class DualStream:
    """The local camera's stdout (camera A, acam) and the remote camera's lines (camera B, fastcam on
    the Pi 3B: UART with checksum, and UDP), as events in arrival order, labelled "A" / "B".
    pairs() gives follow3d_crop's (local frame, newest remote frame, now) for its start-up helpers
    (background relearn, delay test); capture collects camera B's frames with their timestamps
    mapped onto this Pi's clock (clock: dual_core.ClockMap, fed here with the local frames)."""

    def __init__(self, cam, port, sfd, clock):
        self.cam, self.sfd, self.clock = cam, sfd, clock
        self.fd = cam.stdout.fileno()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))
        self.sock.setblocking(False)
        self.buf = self.sbuf = b""
        self.seen = collections.deque(maxlen=256)
        self.n_via = collections.Counter()
        self.n_serial_bad = self.n_dup = 0
        self.capture = None
        self.last = {"A": None, "B": None}
        self.last_spot = {"A": None, "B": None}       # newest frame of each camera that saw the laser spot
        self.last_stats = {"A": "", "B": ""}

    def mapped(self, fr):
        """A camera B (remote) frame with ts on this Pi's clock, or None (no reference edge yet)."""
        t = self.clock.remote_time(fr)
        return None if t is None else dict(fr, ts=t)

    def _add_b(self, fr, via, out):
        key = (fr["seq"], fr["ts"])
        if key in self.seen:
            self.n_dup += 1
            return
        self.seen.append(key)
        self.n_via[via] += 1
        self.last["B"] = fr
        m = self.mapped(fr)
        if m is not None:
            if fr["sst"] == 0:
                self.last_spot["B"] = m
            if self.capture is not None:
                self.capture.append(m)
        out.append(fr)

    def _read_b(self, out):
        if self.sfd >= 0:
            try:
                data = os.read(self.sfd, 16384)
            except BlockingIOError:
                data = b""
            *lines, self.sbuf = (self.sbuf + data).split(b"\n")
            if len(self.sbuf) > 2048:
                self.sbuf = b""
            for line in lines:
                body, sep, ck = line.rpartition(b" *")
                x = 0
                for c in body:
                    x ^= c
                fr = None
                if sep and ck == b"%02x" % x:
                    text = body.decode(errors="replace")
                    if text.startswith("#"):
                        continue
                    try:
                        fr = dc.parse_dual(text)
                    except ValueError:
                        pass
                if fr is None:
                    self.n_serial_bad += bool(line.strip())
                    continue
                self._add_b(fr, "uart", out)
        while True:
            try:
                data = self.sock.recv(1024)
            except BlockingIOError:
                break
            try:
                fr = dc.parse_dual(data.decode(errors="replace"))
            except ValueError:
                continue
            if fr is not None:
                self._add_b(fr, "udp", out)

    def batches(self, timer=None):
        """Wake for camera data or a prediction deadline. select takes a
        fractional timeout, unlike poll's integer milliseconds."""
        fds = [self.fd, self.sock.fileno()]
        if self.sfd >= 0:
            fds.append(self.sfd)
        while True:
            timeout = timer.timeout() if timer is not None else 1.
            ev, _, _ = select.select(fds, [], [], timeout)
            if not ev:
                yield [], clock_us()
                continue
            got_b = []
            self._read_b(got_b)
            lines = []
            if self.fd in ev:
                data = os.read(self.fd, 65536)
                if not data:
                    return
                *lines, self.buf = (self.buf + data).split(b"\n")
            now = time.monotonic_ns() // 1000
            batch = []
            for line in lines:
                line = line.decode(errors="replace")
                if line.startswith("#"):
                    if line.startswith("# 2 s"):
                        self.last_stats["A"] = line.rstrip()
                    else:
                        print("A " + line.rstrip(), file=sys.stderr)
                    continue
                fr = dc.parse_dual(line)
                if fr is None:
                    continue
                self.clock.add_local(fr)
                self.last["A"] = fr
                if fr["sst"] == 0:
                    self.last_spot["A"] = fr
                batch.append(("A", fr))
            batch.extend(("B", fr) for fr in got_b)
            yield batch, now

    def events(self):
        """Startup adapters use camera A first, as before."""
        for batch, now in self.batches():
            for cam, fr in batch or [(None, None)]:
                yield cam, fr, now

    def tracking_events(self, timer):
        for batch, now in self.batches(timer):
            ordered = dc.order_batch(batch, self.clock)
            for i, (cam, fr) in enumerate(ordered or [(None, None)]):
                yield cam, fr, now, i + 1 >= len(ordered)

    def pairs(self):
        for cam, fr, now in self.events():
            if cam == "A":
                yield fr, self.last["B"] or NO_FRAME, now
            else:
                yield None, None, now


class BandCommands:
    """follow3d_crop.delay_test's cmd: its .b() goes to the band camera, now camera B on the Pi 3B."""

    def __init__(self, send):
        self.b = send


class ZeroView:
    """follow3d_crop.zero_galvo's view of the dual stream. zero_galvo wants (o, p, now) with o = the
    stereo calibration's camera B (here camera A, acam on this Pi, whole SLOW frames while "spot 1")
    and p = calibration camera A (camera B, fastcam on the Pi 3B), both spots in 640x400 units.
    One pair per acam frame with the spot: o timed at the start of its exposure (so the settle wait
    covers the whole slow exposure), p the newest fastcam frame that saw the spot after that."""

    def __init__(self, stream):
        self.stream = stream

    def pairs(self, need_b=True):
        """need_b=False: also yield acam spot frames that have no fastcam spot yet (p = None)."""
        for cam, fr, now in self.stream.events():
            if cam != "A":
                if cam is None:
                    yield None, None, now
                continue
            p = self.stream.last_spot["B"]
            t0 = fr["ts"] - (fr["expo"] or 0)
            if fr["sst"] != 0 or ((p is None or p["ts"] < t0) and need_b):
                yield None, None, now
                continue
            if p is not None and p["ts"] < t0:
                p = None
            o = dict(fr, su=(fr["su"] - 0.5) / 2, sv=(fr["sv"] - 0.5) / 2, ts=t0)
            yield o, p, now



def warm_galvo(view, galvo, seconds, lo, hi):
    """Move the galvo around the square lo..hi V (0.1 V steps) for `seconds`, reading the camera
    stream all the while (so neither camera's output backs up). Returns the number of moves."""
    n_side = max(1, int(round((hi - lo) / 0.1)))
    side = np.linspace(lo, hi, n_side + 1)[:-1]
    path = ([(x, lo) for x in side] + [(hi, y) for y in side] + [(x, hi) for x in side[::-1] + (hi - lo) / n_side]
            + [(lo, y) for y in side[::-1] + (hi - lo) / n_side])
    galvo.move(*path[0])
    k, t_end = 0, time.monotonic() + seconds
    for _ in view.pairs():
        for _ in range(8):
            k += 1
            galvo.move(*path[k % len(path)])
        if time.monotonic() > t_end:
            break
    return k


def scan_spots(stream, galvo, codes, lo, hi, band_cmd, band_h=160, frames=ZERO_FRAMES):
    """Step the galvo over codes (each approached from 0.5 V below on both channels) and take the
    laser spot in both cameras. The galvo stands still while a code is measured, so the two
    cameras' spot frames are taken independently (no frame pairing: fastcam's frames arrive some
    ms late, acam's spot frames are short). fastcam only reads a band of rows: for each code its
    band is put around the row where acam (whole frames) sees the spot (the cameras sit side by
    side, so the rows nearly agree), and only its frames after that count. Returns (V, Sd, UV,
    rows): codes seen in both, approach signs (+1, +1), and the median spots (uA, vA, uB, vB) in
    the calibration's 1280x800 pixels (calibration camera A = fastcam on the Pi 3B, B = acam here)."""
    ev = stream.events()
    c0 = codes[0]
    galvo.move(max(c0[0] - 0.5, 0.0), max(c0[1] - 0.5, 0.0))   # to the first code (the centre) before waiting
    galvo.move(*c0)
    t_end = time.monotonic() + 10.0
    for cam, fr, now in ev:                           # acam's spot frames first
        if cam == "A" and fr["sst"] == 0:
            break
        if time.monotonic() > t_end:
            return None, None, None, [f"recal: acam doesn't see the laser spot within 10 s at {c0[0]:g}/{c0[1]:g} V "
                                      f"(is the laser on, on a surface in view?)"]
    V, UV, rows = [], [], []
    for vx, vy in codes:
        vx, vy = min(max(vx, lo), hi), min(max(vy, lo), hi)
        galvo.move(max(vx - 0.5, 0.0), max(vy - 0.5, 0.0))
        galvo.move(vx, vy)
        t_ready = time.monotonic_ns() // 1000 + ZERO_SETTLE_US
        t_end = time.monotonic() + ZERO_TIMEOUT_S
        a, b = [], []                                 # fastcam (calibration camera A), acam (calibration B)
        t_band, last_b = None, None
        for cam, fr, now in ev:
            if cam == "A" and fr["sst"] == 0 and fr["ts"] - (fr["expo"] or 0) > t_ready:
                u, v = (fr["su"] - 0.5) / 2, (fr["sv"] - 0.5) / 2          # 640x400 units, as fastcam's
                if t_band is None:                    # fastcam's band onto the spot's row
                    band_cmd(f"band {int(round(v - band_h / 2))} {band_h}")
                    t_band = time.monotonic_ns() // 1000 + 15_000
                b.append((u, v))
            p = stream.last_spot["B"]
            if t_band is not None and p is not None and p is not last_b and p["ts"] > t_band:
                last_b = p
                a.append((p["su"], p["sv"]))
            if (len(a) >= frames and len(b) >= frames) or time.monotonic() > t_end:
                break
        if len(a) < 3 or len(b) < 3:
            rows.append(f"  code {vx:.2f} {vy:.2f}: spot not seen in both cameras (fastcam {len(a)}, acam {len(b)} frames)")
            continue
        mA, mB = np.median(a, 0), np.median(b, 0)
        V.append((vx, vy))
        UV.append((full(mA[0]), full(mA[1]), full(mB[0]), full(mB[1])))
    galvo.move(5.0, 5.0)
    V = np.array(V, float).reshape(-1, 2)
    return V, np.ones_like(V), np.array(UV, float).reshape(-1, 4), rows


def startup_recal(stream, galvo, laser, to, S, cal, a, lo, hi, cdir):
    """Start-of-run recalibration (tools/stereo/recal.py). Returns (S, cal) to use, or, when it
    fails, a string with the reason: the caller stops then (no fallback to an older recal or to
    --calib as stored, since 2026-12-16). Saves an accepted one to ~/runs/recal_<time>/, and the
    spots and report of a rejected one too."""
    codes = recal.grid_codes(a.recal_grid, a.recal_span) * max(1, a.recal_passes)
    glo, ghi = max(5.0 - a.recal_span, lo), min(5.0 + a.recal_span, hi)
    print(f"recal: galvo warm-up {a.recal_warmup:g} s, then a laser grid of {a.recal_grid}x{a.recal_grid} codes at "
          f"5 +- {a.recal_span} V (+ the centre twice){f', {a.recal_passes} passes' if a.recal_passes > 1 else ''}; "
          f"laser on, keep the object out of the beam", file=sys.stderr, flush=True)
    for _ in range(3):
        to["A"]("spot 1")
    laser.set(True)
    t0 = time.monotonic()
    try:
        if a.recal_warmup > 0:
            n = warm_galvo(ZeroView(stream), galvo, a.recal_warmup, glo, ghi)
            print(f"recal: warm-up {n} moves in {time.monotonic() - t0:.1f} s", file=sys.stderr, flush=True)
        t0 = time.monotonic()
        V, Sd, UV, rows = scan_spots(stream, galvo, codes, lo, hi, to["B"])
    finally:
        to["B"]("band auto")
        laser.set(False)
        for _ in range(3):
            to["A"]("spot 0")
    for r in rows:
        print(r, file=sys.stderr)
    if V is None:
        return rows[-1] if rows else "scan failed"
    else:
        res = recal.recalibrate(V, Sd, UV, S, cal, wall_mm=a.wall_mm, limits=dict(max_turn_deg=a.recal_max_turn))
        for r in res["rows"]:
            print(r, file=sys.stderr)
        print(f"recal: scan {time.monotonic() - t0:.1f} s", file=sys.stderr, flush=True)
        out = os.path.expanduser(f"~/runs/recal_{datetime.datetime.now():%Y%m%d_%H%M%S}")
        try:
            os.makedirs(out, exist_ok=True)
            np.savetxt(os.path.join(out, "spots.csv"), np.c_[V, Sd, UV], delimiter=",", fmt="%.4f",
                       header="v0,v1,s0,s1,uA,vA,uB,vB (calibration camera A = Pi 3B, B = Pi 4B; 1280x800 px)")
            with open(os.path.join(out, "report.txt"), "w") as f:
                f.write("\n".join(rows + res["rows"]) + "\n")
            if res["ok"]:
                base = json.load(open(os.path.join(cdir, "stereo.json")))
                json.dump(recal.stereo_dict(res["S"], base, f"start-of-run recal of {a.calib}"),
                          open(os.path.join(out, "stereo.json"), "w"), indent=2)
                json.dump(dict(res["cal"].to_dict(), source=a.calib, note="start-of-run recal (follow3d_dual.py)",
                               metrics=res["metrics"]), open(os.path.join(out, "galvo.json"), "w"), indent=2)
                print(f"recal accepted, saved {out}", file=sys.stderr, flush=True)
                return res["S"], res["cal"]
        except OSError as e:
            print(f"recal: could not save to {out}: {e}", file=sys.stderr)
            if res["ok"]:
                return res["S"], res["cal"]
        return next((r for r in res["rows"] if "REJECTED" in r), res["rows"][-1] if res["rows"] else "rejected")


def clock_us():
    return time.monotonic_ns() // 1000


class AimLoop:
    """One owner of the DAC. Camera batches and timer wakes share the same
    predictor, freshness checks, jump guard and write rate limit."""
    def __init__(self, args, cal, galvo, laser, guard, delay, moves, clock=clock_us):
        self.args, self.cal, self.galvo = args, cal, galvo
        self.laser, self.guard, self.delay = laser, guard, delay
        self.moves, self.clock = moves, clock
        self.lo, self.hi = map(float, args.range.split(","))
        self.aim = FastAim(cal.g)
        self.angles, self.side = (0., 0.), (0., 0.)
        self.due = -math.inf
        self.armed = False
        self.work_us = 700.  # solve plus DAC write, refined on each move
        self.leads = []
        self.coast = self.between = self.streak = 0

    def timeout(self):
        if not self.armed:
            return 1.
        return max(0., min(1., (self.due - self.clock()) / 1e6))

    def stop(self):
        self.armed = False
        self.streak = 0
        self.laser.set(False)

    def tick(self, F, frame, used):
        a, g = self.args, self.galvo
        if a.no_aim or not F.ready():
            self.stop()
            return None
        start = self.clock()
        if start < self.due or (not frame and not self.armed):
            return None
        # Skip elapsed deadlines. Never issue a burst to catch up.
        self.due = start + a.aim_us
        target = start + self.work_us + self.delay + a.hold * a.aim_us
        p = F.aim_point(target, COAST_US, predict=not a.no_predict)
        if p is None:
            self.stop()
            return None
        angles = self.aim.angles_for(p, guess=self.angles)
        if not all(map(math.isfinite, angles)):
            self.stop()
            return None
        volts, side = dc.tracking_codes(self.cal, angles, (g.x, g.y), self.side)
        tx, ty = (min(max(v, self.lo), self.hi) for v in volts)
        if self.guard is not None:
            ne = self.guard.n_engaged
            tx, ty = self.guard(tx, ty, g.x, g.y, self.clock())
            if self.guard.n_engaged != ne:
                print("jump guard engaged", file=sys.stderr, flush=True)
        step = max(abs(tx - g.x), abs(ty - g.y))
        if a.max_step > 0 and step > a.max_step:
            k = a.max_step / step
            tx, ty = g.x + (tx - g.x) * k, g.y + (ty - g.y) * k
        # A scheduler stall during the solve must not send an expired aim.
        now = self.clock()
        if (not math.isfinite(tx + ty) or now - start >= a.aim_us
                or now + self.delay + a.hold * a.aim_us > min(F.t_a_used, F.t_b_used) + F.a_age):
            self.stop()
            return None
        self.armed = not a.no_predict
        self.angles = angles
        result = None
        if step > .002:
            g.move(tx, ty)
            done = self.clock()
            self.work_us += .1 * (min(done - start, 2 * a.aim_us) - self.work_us)
            self.side = side
            lead = (target - F.ekf.t) / 1000
            self.leads.append(lead)
            self.coast += not used
            self.between += not frame
            result = p, lead
            self.moves.write(f"{start}\t{done}\t{target:.0f}\t{F.ekf.t:.0f}\t{int(not frame)}\t"
                             f"{p[0]:.2f}\t{p[1]:.2f}\t{p[2]:.2f}\t{g.x:.4f}\t{g.y:.4f}\n")
        self.streak += 1
        if self.streak >= 2:
            self.laser.set(True)
        return result


def acam_exposure(options):
    """Use shorter full frames for dual tracking only. Preserve explicit
    acam overrides and the standalone camera's original option defaults."""
    if any(opt.startswith(("-E", "-j", "-P")) for opt in options):
        return []
    # 3100 us x 200 matches the old 9754 us x 64 to within 1%.
    return ["-E", str(int(dc.ACQUIRE_US)), "-j", "200"]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--peer", type=int, default=5005, help="UDP port for camera B's (fastcam on the Pi 3B) frame lines")
    ap.add_argument("--calib", default="calib/galvo-2026-12-15d-fast", help="dir with stereo.json and galvo.json, relative to the repo")
    ap.add_argument("--duration", type=float, default=0, help="s of tracking (0 = until stopped)")
    ap.add_argument("--fps", type=float, default=300, help="camera B's frame rate (fastcam.sh -f on the Pi 3B; must match). 300: at 400 the Pi 3B has no headroom (2.5 ms a frame, ~2.1 ms used)")
    ap.add_argument("--a-max-fps", type=float, default=400, help="cap camera A's fast mode (acam -M; 0 = its "
                    "maximum, ~805 fps): this Pi's Python fusion keeps up with ~400 camera A lines a second")
    ap.add_argument("--aim-us", type=float, default=dc.AIM_US, help="prediction period in us, including between frames (default %(default)g)")
    ap.add_argument("--range", default="0.5,9.5", help="DAC limits, V")
    ap.add_argument("--max-step", type=float, default=0, help="largest DAC change per command, V (0 = no limit)")
    jump_guard.add_args(ap)
    ap.add_argument("--depth", default="200,6000", help="accepted distance from camera A, mm")
    ap.add_argument("--k", type=int, default=5, help="blobs per frame in camera A's lines (acam -k)")
    ap.add_argument("--q", type=float, default=dc.DEFAULT_Q, help="filter: white-jerk PSD, mm^2/s^5")
    ap.add_argument("--a-px", type=float, default=1.5, help="filter: camera A blob error, px (1280x800)")
    ap.add_argument("--b-px", type=float, default=1.0, help="filter: camera B blob error, px (640x400)")
    ap.add_argument("--gate", type=float, default=16.0, help="largest normalised innovation (NIS, 2 dof) of a blob the filter takes")
    ap.add_argument("--lost-runs", type=int, default=20, help="camera B frames in a row without the object before acquisition (20 = 67 ms at 300 fps, like --a-lost-ms; was 5: on 2026-12-15 camera B's band lost the ball for short stretches while camera A had it, and 140 of 149 tracks ended so in a replay, median 38 ms; with 20 tracks held twice as long)")
    ap.add_argument("--a-lost-ms", type=float, default=60.0, help="ms without an accepted camera A measurement before acquisition")
    ap.add_argument("--init-gap", type=float, default=40.0, help="CONFIRM: largest ray gap, mm (up to 1 m; scaled by depth beyond)")
    ap.add_argument("--confirm-ms", type=float, default=50.0, help="CONFIRM: how long camera B gets to find the candidate")
    ap.add_argument("--remote-offset-us", type=float, default=0.0, help="the Pi 3B's frames on this clock: optical offset between the Pis, us (timing_check.py, 2026-12-15: +5..+18, within noise; see dual_core.py)")
    ap.add_argument("--lead-ms", type=float, default=None, help="use this D instead of the delay test, ms")
    ap.add_argument("--hold", type=float, default=0.5, help="aim this many aim periods (--aim-us) after the command shows")
    ap.add_argument("--no-predict", action="store_true", help="aim at the filter's latest position, not ahead")
    ap.add_argument("--no-delay-test", action="store_true", help="skip the delay test (D = --lead-ms or %g ms)" % DEFAULT_LEAD_MS)
    ap.add_argument("--delay-steps", type=int, default=40)
    ap.add_argument("--delay-only", action="store_true", help="zero, background, delay test, then stop")
    ap.add_argument("--no-aim", action="store_true", help="never move the galvo, laser always off (also skips the zero and the delay test)")
    ap.add_argument("--laser-gpio", type=int, default=LASER_GPIO,
                    help="GPIO that switches the laser (high = on; -1 = no switch, the laser as wired)")
    ap.add_argument("--laser-always-on", dest="laser_always_on", action="store_true", default=True,
                    help="(default since 2026-12-14) laser on from the start until exit, not only while tracked "
                         "(also during acquisition, the background re-learn and with --no-aim); both cameras keep "
                         "its dot out of their background (acam / fastcam -K)")
    ap.add_argument("--laser-switched", dest="laser_always_on", action="store_false",
                    help="the old behaviour: laser on only for the zero, the delay test and while tracked")
    ap.add_argument("--startup", choices=("recal", "zero", "none"), default="recal",
                    help="at start: recal (default) = refit camera B's pitch/roll and the galvo's offsets and gains "
                         "from a laser grid (tools/stereo/recal.py); zero = the old 3x3 galvo-offset zero; none = "
                         "use --calib as stored")
    ap.add_argument("--no-zero", action="store_true", help="same as --startup none")
    ap.add_argument("--recal-grid", type=int, default=7, help="recal: codes per axis")
    ap.add_argument("--recal-span", type=float, default=3.0, help="recal: grid at 5 V +- this, V")
    ap.add_argument("--recal-warmup", type=float, default=20.0,
                    help="recal: s of galvo motion (the grid's outline) before the scan; the horizontal mirror "
                         "wanders by up to +-20 px in its first ~13 s of motion (campaigns of 2026-12-15/16)")
    ap.add_argument("--recal-passes", type=int, default=1, help="recal: scan the grid this many times (all are fitted)")
    ap.add_argument("--recal-max-turn", type=float, default=2.0,
                    help="recal: reject if camera B's pitch or roll moved more than this against --calib, deg "
                         "(raise it after a camera was re-seated)")
    ap.add_argument("--wall-mm", type=float, default=None,
                    help="recal: tape from the top front edge of the front rail (level) to the wall, mm; sets the "
                         "stereo yaw (else it is kept from --calib)")
    ap.add_argument("--zero-span", type=float, default=1.5, help="zero grid: 5 V +- this, V")
    ap.add_argument("--zero-max-mrad", type=float, default=6.0)
    ap.add_argument("--zero-required", action="store_true",
                    help="--startup zero: stop if the zero fails instead of using the last good one "
                         "(a failed recal always stops)")
    ap.add_argument("--peer-host", default="192.168.1.94", help="the Pi 3B, for commands")
    ap.add_argument("--ctrl-port", type=int, default=5006, help="command port of acam (here) and fastcam (Pi 3B) (-C)")
    ap.add_argument("--serial", default="/dev/ttyAMA0", help="UART for camera B's lines and its commands; '' = UDP only")
    ap.add_argument("--baud", type=int, default=3000000)
    ap.add_argument("--no-bg", action="store_true", help="don't learn the background from scratch after the zero")
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    ap.add_argument("--log", default=os.path.expanduser(f"~/runs/follow3d_dual_{stamp}.csv"))
    ap.add_argument("--lines", default=os.path.expanduser(f"~/runs/follow3d_dual_{stamp}_lines.txt"),
                    help="both cameras' frame lines (camera, tab, line); '' = off")
    ap.add_argument("--snap", nargs="?", const=os.path.expanduser(f"~/runs/follow3d_dual_{stamp}_acam.snap"), default=None,
                    help="acam -O: save the raw pixels it searches (and its background every 2 s) for snap_view.py; "
                         "without a file: next to the log")
    ap.add_argument("--snap-mbps", type=float, default=24.0, help="acam -o: snapshot rate cap, MB/s (the SD card writes ~28)")
    ap.add_argument("acam", nargs="*", help="options passed to this Pi's acam (after --)")
    a = ap.parse_args()
    if not math.isfinite(a.aim_us) or a.aim_us <= 0:
        ap.error("--aim-us must be positive")
    guard = jump_guard.from_args(a)
    lo, hi = (float(v) for v in a.range.split(","))
    zlo, zhi = (float(v) for v in a.depth.split(","))
    if not 0 <= lo < hi <= 10:
        ap.error("--range must lie within 0..10")
    period_us = 1e6 / a.fps

    cdir = os.path.join(ROOT, a.calib)
    S = stereo.Stereo.from_json(os.path.join(cdir, "stereo.json"))
    cal = gmodel.Calibration.from_dict(json.load(open(os.path.join(cdir, "galvo.json"))))
    F = dc.Fusion(S, q=a.q, a_px=a.a_px, b_px=a.b_px, lost_runs=a.lost_runs, gate_nis=a.gate,
                  remote_offset_us=a.remote_offset_us, depth=(zlo, zhi), init_gap=a.init_gap,
                  confirm_us=a.confirm_ms * 1000, a_lost_us=a.a_lost_ms * 1000, b_period_us=period_us,
                  acam_cal="B", local="A")

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)
    if a.laser_always_on and a.laser_gpio < 0:
        ap.error("--laser-always-on needs the laser switch (--laser-gpio >= 0); use --laser-switched with --laser-gpio -1")
    cam_args = (["-k", str(a.k), "-C", str(a.ctrl_port)] + (["-M", str(a.a_max_fps)] if a.a_max_fps > 0 else [])
                + (["-K"] if a.laser_always_on else []) + (["-O", a.snap, "-o", str(a.snap_mbps)] if a.snap else [])
                + acam_exposure(a.acam) + a.acam)
    cam = subprocess.Popen([os.path.join(HERE, "acam")] + cam_args, stdout=subprocess.PIPE, bufsize=0)
    if a.no_aim:
        class _Hold:
            def __init__(self):
                self.x, self.y = read_pos()

            def close(self):
                pass
        galvo = _Hold()
    else:
        galvo = TrackGalvo()
    laser = Laser(a.laser_gpio, always=a.laser_always_on)    # off from here on (--no-aim: kept off), or on for good
    if a.laser_always_on:
        print(f"laser ALWAYS ON (GPIO {a.laser_gpio}) until this program ends: keep faces out of the beam area",
              file=sys.stderr, flush=True)
    sfd = -1
    if a.serial:
        try:
            sfd = open_port(a.serial, a.baud)
        except OSError as e:
            print(f"UART {a.serial}: {e}; camera B over UDP only", file=sys.stderr)
    stream = DualStream(cam, a.peer, sfd, F.clock)
    cmd = Commander(a.ctrl_port, a.peer_host, sfd)                # .b: this Pi, .a: the Pi 3B
    to = {"A": cmd.b, "B": cmd.a}                                 # camera A = acam here, camera B = fastcam there
    send = lambda out: [to[c](m) for c, m in out]   # noqa: E731
    D = (a.lead_ms * 1000) if a.lead_ms is not None else DEFAULT_LEAD_MS * 1000
    nis_a, nis_b = [], []
    timer = moves_file = moves = None
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    log_file = open(a.log, "w")
    log = AsyncWriter(log_file.write)
    print(f"log: {a.log}" + (f", acam snapshots: {a.snap}" if a.snap else ""), file=sys.stderr)
    lines_file = open(a.lines, "w") if a.lines else None
    lines = AsyncWriter(lines_file.write) if lines_file else None
    log.write("cam,seq,ts,t_meas_us,mode,n,u,v,nis,used,X,Y,Z,vX,vY,vZ,aimX,aimY,aimZ,lead_ms,dac_x,dac_y,proc_us,lag_us,"
              "miss,grow,cmode,wx0,wy0,wx1,wy1,y0,h,event,pred_u,pred_v\n")
    t_start = t_print = None
    try:
        to["B"]("sweep")
        to["A"]("acq")
        startup = "none" if (a.no_aim or a.no_zero) else a.startup
        if startup == "recal":
            res = startup_recal(stream, galvo, laser, to, S, cal, a, lo, hi, cdir)
            if isinstance(res, str):
                raise SystemExit(f"ERROR: start-up recalibration failed, stopping ({res.strip()}). "
                                 f"Start again, or use --startup none to run with {a.calib} as stored.")
            S, cal = res
            F.set_stereo(S)
        elif startup == "zero":
            print(f"galvo zero: 3x3 codes at 5 +- {a.zero_span} V; laser on, keep the object out of the beam",
                  file=sys.stderr, flush=True)
            for _ in range(3):
                to["A"]("spot 1")
            laser.set(True)
            try:
                new, rows = zero_galvo(ZeroView(stream), galvo, cal, S, a.zero_span, a.zero_max_mrad, lo, hi)
            finally:
                laser.set(False)
            for _ in range(3):
                to["A"]("spot 0")
            for r in rows:
                print(r, file=sys.stderr)
            if new is not None:
                cal = new
                out = os.path.expanduser(f"~/runs/galvo_zero_{datetime.datetime.now():%Y%m%d_%H%M%S}.json")
                try:
                    json.dump(dict(cal.to_dict(), source=a.calib, note="offsets from the start-up zero of follow3d_dual.py"),
                              open(out, "w"), indent=2)
                    print(f"zero accepted, saved {out}", file=sys.stderr)
                except OSError as e:
                    print(f"zero accepted (not saved: {e})", file=sys.stderr)
            elif a.zero_required:
                print("zero failed and --zero-required: stopping", file=sys.stderr)
                return
            else:
                zs = sorted(glob.glob(os.path.expanduser("~/runs/galvo_zero_*.json")))
                try:
                    z = json.load(open(zs[-1]))
                    if z.get("source") != a.calib:
                        raise ValueError(f"made with {z.get('source')}")
                    cal.offset = np.array(z["offset_V"], float)
                    print(f"zero FAILED: aiming with the last good zero, {zs[-1]}", file=sys.stderr)
                except (IndexError, OSError, KeyError, ValueError) as e:
                    print(f"zero FAILED: aiming with the calibration's offsets (no last zero: {e})", file=sys.stderr)
        if not a.no_bg:
            print("new background in both cameras: keep the object out of view for ~1.5 s", file=sys.stderr, flush=True)
            print(relearn_background(stream, ["127.0.0.1", a.peer_host], a.ctrl_port), file=sys.stderr, flush=True)
        if not a.no_aim and not a.no_delay_test and a.lead_ms is None:
            print("delay test: laser on, the galvo steps around the middle", file=sys.stderr, flush=True)
            laser.set(True)
            try:
                Dm, rows = delay_test(stream, galvo, BandCommands(to["B"]), a.delay_steps)   # camera B, mapped here
            finally:
                laser.set(False)
            for r in rows:
                print(r, file=sys.stderr)
            if Dm is not None:
                D = Dm
            else:
                print(f"delay test failed: D = {D / 1000:.2f} ms", file=sys.stderr)
        print(f"lead: D {D / 1000:.2f} ms + hold {a.hold:g} x {a.aim_us / 1000:.2f} ms", file=sys.stderr, flush=True)
        if a.delay_only:
            return
        send([("A", "acq"), ("B", "idle")])

        moves_path = os.path.splitext(a.log)[0] + "_moves.tsv"
        moves_file = open(moves_path, "w")
        moves = AsyncWriter(moves_file.write)
        moves.write("start_us\tdone_us\ttarget_us\tstate_us\tbetween\tX\tY\tZ\tdac_x\tdac_y\n")
        timer = AimLoop(a, cal, galvo, laser, guard, D, moves)
        for cam_n, fr, now, batch_end in stream.tracking_events(timer):
            if t_start is None:
                t_start = t_print = now
                print("dual-rate tracking: acquisition in camera A", file=sys.stderr, flush=True)
            if fr is not None:
                t0 = time.perf_counter()
                if lines:
                    lines.write(f"{cam_n}\t{fr['raw']}\n")
                mode0 = F.mode
                out = F.on_b(fr, now) if cam_n == "B" else F.on_a(fr, now)
                send(out)
                row = F.row
                if F.mode != mode0 or row.get("event"):
                    print(f"{F.mode}: {row.get('event') or ''}", file=sys.stderr, flush=True)
                if row.get("used"):
                    (nis_a if cam_n == "A" else nis_b).append(row["nis"])
                if not batch_end and not F.ready():
                    timer.stop()
            # Consume all data from the poll first. A timeout has no frame,
            # cannot count as a measurement, and never changes fusion state.
            move = None
            if batch_end:
                move = timer.tick(F, fr is not None, bool(fr is not None and F.row.get("used")))
            if fr is not None:
                aimP, lead = move or (None, math.nan)
                f3 = lambda v: "nan,nan,nan" if v is None else f"{v[0]:.1f},{v[1]:.1f},{v[2]:.1f}"   # noqa: E731
                kx = F.ekf.x[:3] if F.ekf.n else None
                kv = F.ekf.x[3:6] if F.ekf.n else None
                uv = row.get("uv") or (math.nan, math.nan)
                pu, pv = row.get("pred") or (math.nan, math.nan)   # filter's prediction there, before the update
                tm = row.get("t")
                log.write(f"{cam_n},{fr['seq']},{fr['ts']},{'' if tm is None else int(tm)},{F.mode},{row.get('n', 0)},"
                          f"{uv[0]:.2f},{uv[1]:.2f},{row.get('nis', math.nan):.2f},{row.get('used', 0)},{f3(kx)},{f3(kv)},"
                          f"{f3(aimP)},{lead:.2f},{galvo.x:.4f},{galvo.y:.4f},{int((time.perf_counter() - t0) * 1e6)},"
                          f"{'' if tm is None else int(now - tm)},{fr['miss']},{fr['grow']},{fr['cmode']},"
                          f"{fr['wx0']},{fr['wy0']},{fr['wx1']},{fr['wy1']},{fr['y0']},{fr['h']},"
                          f"\"{row.get('event') or ''}\",{pu:.2f},{pv:.2f}\n")
            if now - t_print > 500_000:
                t_print = now
                if F.mode == dc.TRACK and F.ekf.n:
                    P, vel = F.ekf.at(now)
                    obj = (f"object {P[0]:6.0f} {P[1]:6.0f} {P[2]:6.0f} mm  {np.linalg.norm(vel) / 1000:4.1f} m/s  "
                           f"A {F.n_A} B {F.n_B} updates")
                else:
                    obj = f"-- {F.mode} --"
                print(f"{obj}  dac {galvo.x:5.2f} {galvo.y:5.2f}  frames A {F.stats['a_frames']} B {F.stats['b_frames']}",
                      file=sys.stderr, flush=True)
            if a.duration and t_start is not None and now - t_start > a.duration * 1e6:
                break
    except KeyboardInterrupt:
        pass
    finally:
        # no more Ctrl-C / SIGTERM from here: one that came while cleaning up (timeout -s INT, or acam
        # ending on the same Ctrl-C first) used to interrupt this before the laser was off
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        laser.close()                                            # first: off, and the pin back to an input
        cam.terminate()
        if not a.no_aim:
            try:
                galvo.move(5.0, 5.0)
            except Exception as e:  # noqa: BLE001
                print(f"could not park the galvo: {e}", file=sys.stderr)
        galvo.close()
        log.close()
        log_file.close()
        if moves:
            moves.close()
            moves_file.close()
        if lines:
            lines.close()
            lines_file.close()
        cam.wait()
        if sfd >= 0:
            os.close(sfd)
    if timer is None:
        return
    med = lambda v: f"{sorted(v)[len(v) // 2]:.1f}" if v else "-"   # noqa: E731
    st = F.stats
    print(f"frames A {st['a_frames']} (too old {st['a_old']}) B {st['b_frames']} (not on this clock {st['b_unmapped']}, too old {st.get('b_old', 0)}); "
          f"used A {st['a_used']} B {st['b_used']} (median NIS A {med(nis_a)} B {med(nis_b)}); gated out A {st['a_gated']} "
          f"B {st['b_gated']}; candidates {st['acq']}, confirmed {st['confirm_ok']}, not confirmed {st['confirm_fail']}, "
          f"lost {st['lost']}; camera B lines over {', '.join(f'{k} {v}' for k, v in stream.n_via.items()) or '-'} "
          f"(damaged {stream.n_serial_bad}); galvo moves {len(timer.leads)} ({timer.coast} without a measurement, {timer.between} between polls); "
          f"median lead {med(timer.leads)} ms; galvo left at {galvo.x:.2f} {galvo.y:.2f}; laser {laser.summary()}; "
          f"log {a.log}, moves {moves_path}", file=sys.stderr)
    print(guard.summary() if guard is not None else "jump guard off (--no-jump-guard)", file=sys.stderr)


if __name__ == "__main__":
    main()
