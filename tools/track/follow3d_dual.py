#!/usr/bin/env python3
"""Dual-rate stereo aiming (plan.md): one slow full-resolution camera, one fast cropping camera.
Runs on the Pi 4B. follow3d_crop.py (both cameras banded at 400 fps) stays as it is.

Cameras:
  A  Pi 3B, slowcam (~/llts/tools/track/slowcam.sh there): 1280x800, 10 ms exposure, 50 fps, never
     crops, discards frames it has no time for; search window around "pred", grown until the next
     frame; whole-frame search in acquisition. Lines over the UART (and UDP, backup).
  B  this Pi, fastcam (started here): bands at 400 fps, search window in the band around its own
     prediction, grown until the next frame; idle during acquisition.
  Both keep their background up to date all the time (det3.h); there is no frozen background.
Fusion (dual_core.py): one EKF in 3D fed by each camera's view ray at that frame's own time (camera
  A's frames are put on this Pi's clock through the reference pulse), the modes TRACK / ACQUIRE /
  CONFIRM, and the commands to the cameras. lost_runs (5) search runs in a row (frames of either
  camera) without the object switch to acquisition.
Aim: as follow3d_crop.py, at the filter's position for t_command + D + hold x camera B's frame
  period; the delay test (camera B), the galvo zero (both cameras see the laser spot; camera A
  only while "spot 1") and the background re-learn at start are follow3d_crop.py's.

Laser safety: the beam scans the zero grid and the delay steps at start and then follows the
object, so keep faces out of the area the galvo can reach.

usage: follow3d_dual.py [--fps 400] [--a-fps 50] [--q MM2_S5] [--lost-runs 5] [--lead-ms D | --no-delay-test]
                        [--a-offset-us -160] [follow3d_crop.py's options] [-- fastcam options]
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
from follow3d_crop import (AsyncWriter, Commander, FastAim, TrackGalvo, delay_test, relearn_background,  # noqa: E402
                           zero_galvo)
from galvo_move import read_pos  # noqa: E402
from uart_check import open_port  # noqa: E402
import galvo as gmodel  # noqa: E402
import stereo  # noqa: E402

SYNC_OFFSET_US = -160.0      # camera B's frames start 160 us late (sync_check.py, 2026-12-01)
COAST_US = 30_000
DEFAULT_LEAD_MS = 2.5
NO_A = {"ts": 0, "sst": 1, "su": -1.0, "sv": -1.0}


def _exit(signum, frame):
    raise SystemExit(128 + signum)


class DualStream:
    """fastcam's stdout (camera B) and slowcam's lines (camera A: UART with checksum, and UDP),
    as events in arrival order. pairs() gives follow3d_crop's (camera B frame, camera A frame, now)
    for its start-up helpers (background, delay test); capture collects camera B's frames."""

    def __init__(self, cam, port, sfd):
        self.cam, self.sfd = cam, sfd
        self.fd = cam.stdout.fileno()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))
        self.sock.setblocking(False)
        self.buf = self.sbuf = b""
        self.seen = collections.deque(maxlen=64)
        self.n_via = collections.Counter()
        self.n_serial_bad = self.n_dup = 0
        self.capture = None
        self.last_a = None
        self.last_b = None
        self.last_b_spot = None
        self.last_stats = {"A": "", "B": ""}

    def _add_a(self, fr, via, out):
        key = (fr["seq"], fr["ts"])
        if key in self.seen:
            self.n_dup += 1
            return
        self.seen.append(key)
        self.n_via[via] += 1
        self.last_a = fr
        out.append(fr)

    def _read_a(self, out):
        if self.sfd >= 0:
            try:
                data = os.read(self.sfd, 8192)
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
                self._add_a(fr, "uart", out)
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
                self._add_a(fr, "udp", out)

    def events(self):
        """Yields (cam, frame, now): cam "A" or "B", or (None, None, now) about every second."""
        pl = select.poll()
        pl.register(self.fd, select.POLLIN)
        pl.register(self.sock.fileno(), select.POLLIN)
        if self.sfd >= 0:
            pl.register(self.sfd, select.POLLIN)
        while True:
            ev = dict(pl.poll(1000))
            got_a = []
            self._read_a(got_a)
            lines = []
            if self.fd in ev:
                data = os.read(self.fd, 65536)
                if not data:
                    return
                *lines, self.buf = (self.buf + data).split(b"\n")
            now = time.monotonic_ns() // 1000
            for fr in got_a:
                yield "A", fr, now
            for line in lines:
                line = line.decode(errors="replace")
                if line.startswith("#"):
                    if line.startswith("# 2 s"):
                        self.last_stats["B"] = line.rstrip()
                    else:
                        print("B " + line.rstrip(), file=sys.stderr)
                    continue
                fr = dc.parse_dual(line)
                if fr is None:
                    continue
                if self.capture is not None:
                    self.capture.append(fr)
                self.last_b = fr
                if fr["sst"] == 0:
                    self.last_b_spot = fr
                yield "B", fr, now
            if not got_a and not lines:
                yield None, None, now

    def pairs(self):
        for cam, fr, now in self.events():
            if cam == "B":
                yield fr, self.last_a or NO_A, now
            else:
                yield None, None, now


class ZeroView:
    """follow3d_crop.zero_galvo's view of the dual stream: one pair per new camera A frame, with
    camera A's spot in 640x400 units (zero_galvo converts with u_full = 2 u + 0.5) and, as camera B's
    frame, the newest one that saw the spot, timed at the start of camera A's exposure (so the
    settle wait covers the whole slow exposure)."""

    def __init__(self, stream, clock):
        self.stream, self.clock = stream, clock

    def pairs(self):
        for cam, fr, now in self.stream.events():
            if cam == "B":
                self.clock.add_b(fr)
                continue
            if cam != "A":
                yield None, None, now
                continue
            t = self.clock.frame_time(fr)
            b = self.stream.last_b_spot
            if t is None or b is None or now - b["ts"] > 60_000:
                yield None, None, now
                continue
            p = dict(fr, su=(fr["su"] - 0.5) / 2, sv=(fr["sv"] - 0.5) / 2)
            o = dict(b, ts=t - fr["expo"])
            yield o, p, now


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--peer", type=int, default=5005, help="UDP port for camera A's (Pi 3B) frame lines")
    ap.add_argument("--calib", default="calib/galvo-2026-11-30-fast", help="dir with stereo.json and galvo.json, relative to the repo")
    ap.add_argument("--duration", type=float, default=0, help="s of tracking (0 = until stopped)")
    ap.add_argument("--fps", type=float, default=400, help="camera B's frame rate (fastcam -f)")
    ap.add_argument("--a-fps", type=float, default=50, help="camera A's frame rate (slowcam -f on the Pi 3B)")
    ap.add_argument("--range", default="0.5,9.5", help="DAC limits, V")
    ap.add_argument("--max-step", type=float, default=0, help="largest DAC change per frame, V (0 = no limit)")
    jump_guard.add_args(ap)
    ap.add_argument("--depth", default="200,6000", help="accepted distance from camera A, mm")
    ap.add_argument("--k", type=int, default=5, help="blobs per frame in camera B's lines (fastcam -k)")
    ap.add_argument("--q", type=float, default=1e10, help="filter: white-jerk PSD, mm^2/s^5")
    ap.add_argument("--a-px", type=float, default=1.5, help="filter: camera A blob error, px (1280x800)")
    ap.add_argument("--b-px", type=float, default=1.0, help="filter: camera B blob error, px (640x400)")
    ap.add_argument("--gate", type=float, default=16.0, help="largest normalised innovation (NIS, 2 dof) of a blob the filter takes")
    ap.add_argument("--lost-runs", type=int, default=5, help="search runs in a row without the object before acquisition")
    ap.add_argument("--init-gap", type=float, default=40.0, help="CONFIRM: largest ray gap, mm (up to 1 m; scaled by depth beyond)")
    ap.add_argument("--confirm-ms", type=float, default=50.0, help="CONFIRM: how long camera B gets to find the candidate")
    ap.add_argument("--a-offset-us", type=float, default=-160.0, help="camera A's frames on this clock: optical offset between the Pis, us (see dual_core.py)")
    ap.add_argument("--lead-ms", type=float, default=None, help="use this D instead of the delay test, ms")
    ap.add_argument("--hold", type=float, default=0.5, help="aim this many camera B frame periods after the command shows")
    ap.add_argument("--no-predict", action="store_true", help="aim at the filter's latest position, not ahead")
    ap.add_argument("--no-delay-test", action="store_true", help="skip the delay test (D = --lead-ms or %g ms)" % DEFAULT_LEAD_MS)
    ap.add_argument("--delay-steps", type=int, default=40)
    ap.add_argument("--delay-only", action="store_true", help="zero, background, delay test, then stop")
    ap.add_argument("--no-aim", action="store_true", help="never move the galvo (also skips the zero and the delay test)")
    ap.add_argument("--no-zero", action="store_true", help="skip the galvo zero at start, use the calibration's offsets")
    ap.add_argument("--zero-span", type=float, default=1.5, help="zero grid: 5 V +- this, V")
    ap.add_argument("--zero-max-mrad", type=float, default=6.0)
    ap.add_argument("--zero-required", action="store_true", help="stop if the zero fails instead of using the old offsets")
    ap.add_argument("--peer-host", default="192.168.1.94", help="the Pi 3B, for commands")
    ap.add_argument("--ctrl-port", type=int, default=5006, help="command port of fastcam and slowcam (-C)")
    ap.add_argument("--serial", default="/dev/ttyAMA0", help="UART for camera A's lines and its commands; '' = UDP only")
    ap.add_argument("--baud", type=int, default=3000000)
    ap.add_argument("--sync-offset-us", type=float, default=SYNC_OFFSET_US)
    ap.add_argument("--no-bg", action="store_true", help="don't learn the background from scratch after the zero")
    stamp = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    ap.add_argument("--log", default=os.path.expanduser(f"~/runs/follow3d_dual_{stamp}.csv"))
    ap.add_argument("--lines", default=os.path.expanduser(f"~/runs/follow3d_dual_{stamp}_lines.txt"),
                    help="both cameras' frame lines (camera, tab, line); '' = off")
    ap.add_argument("fastcam", nargs="*", help="options passed to this Pi's fastcam (after --)")
    a = ap.parse_args()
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
                  a_offset_us=a.a_offset_us, depth=(zlo, zhi), init_gap=a.init_gap, confirm_us=a.confirm_ms * 1000,
                  a_period_us=1e6 / a.a_fps, b_period_us=period_us)

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)
    cam_args = ["-k", str(a.k), "-C", str(a.ctrl_port), "-O", f"{a.sync_offset_us:g}", "-f", f"{a.fps:g}"] + a.fastcam
    cam = subprocess.Popen([os.path.join(HERE, "fastcam")] + cam_args, stdout=subprocess.PIPE, bufsize=0)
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
    stream = DualStream(cam, a.peer, sfd)
    cmd = Commander(a.ctrl_port, a.peer_host, sfd)
    send = lambda out: [(cmd.a if c == "A" else cmd.b)(m) for c, m in out]   # noqa: E731
    D = (a.lead_ms * 1000) if a.lead_ms is not None else DEFAULT_LEAD_MS * 1000
    last_t, last_s = np.zeros(2), [0, 0]
    w_dac = 300.0
    n_aimed = n_coast = 0
    leads, nis_a, nis_b = [], [], []
    os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
    log_file = open(a.log, "w")
    log = AsyncWriter(log_file.write)
    print(f"log: {a.log}", file=sys.stderr)
    lines_file = open(a.lines, "w") if a.lines else None
    lines = AsyncWriter(lines_file.write) if lines_file else None
    log.write("cam,seq,ts,t_meas_us,mode,n,u,v,nis,used,X,Y,Z,vX,vY,vZ,aimX,aimY,aimZ,lead_ms,dac_x,dac_y,proc_us,lag_us,"
              "miss,grow,cmode,wx0,wy0,wx1,wy1,y0,h,event\n")
    t_start = t_print = None
    try:
        cmd.b("sweep")
        cmd.a("acq")
        if not a.no_aim and not a.no_zero:
            print(f"galvo zero: 3x3 codes at 5 +- {a.zero_span} V; laser on, keep the object out of the beam",
                  file=sys.stderr, flush=True)
            for _ in range(3):
                cmd.a("spot 1")
            new, rows = zero_galvo(ZeroView(stream, F.clock), galvo, cal, S, a.zero_span, a.zero_max_mrad, lo, hi)
            for _ in range(3):
                cmd.a("spot 0")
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
        print(f"lead: D {D / 1000:.2f} ms + hold {a.hold:g} x {period_us / 1000:.2f} ms", file=sys.stderr, flush=True)
        if a.delay_only:
            return
        send([("A", "acq"), ("B", "idle")])

        for cam_n, fr, now in stream.events():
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
                aimP, lead = None, math.nan
                # aim on camera B's frames (every 2.5 ms)
                if cam_n == "B" and not a.no_aim and F.ready():
                    t_cmd = time.monotonic_ns() // 1000 + w_dac
                    t_aim = F.ekf.t if a.no_predict else t_cmd + D + a.hold * period_us
                    Pa = F.aim_point(t_aim, COAST_US)
                    tt = aim.angles_for(Pa, guess=last_t) if Pa is not None else np.array([math.nan, math.nan])
                    if np.all(np.isfinite(tt)):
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
                            w_dac = 0.9 * w_dac + 0.1 * (time.monotonic_ns() // 1000 - tw)
                            n_aimed += 1
                            n_coast += not row.get("used")
                            aimP, lead = Pa, (t_aim - F.ekf.t) / 1000
                            leads.append(lead)
                        last_t = tt
                f3 = lambda v: "nan,nan,nan" if v is None else f"{v[0]:.1f},{v[1]:.1f},{v[2]:.1f}"   # noqa: E731
                kx = F.ekf.x[:3] if F.ekf.n else None
                kv = F.ekf.x[3:6] if F.ekf.n else None
                uv = row.get("uv") or (math.nan, math.nan)
                tm = row.get("t")
                log.write(f"{cam_n},{fr['seq']},{fr['ts']},{'' if tm is None else int(tm)},{F.mode},{row.get('n', 0)},"
                          f"{uv[0]:.2f},{uv[1]:.2f},{row.get('nis', math.nan):.2f},{row.get('used', 0)},{f3(kx)},{f3(kv)},"
                          f"{f3(aimP)},{lead:.2f},{galvo.x:.4f},{galvo.y:.4f},{int((time.perf_counter() - t0) * 1e6)},"
                          f"{'' if tm is None else int(now - tm)},{fr['miss']},{fr['grow']},{fr['cmode']},"
                          f"{fr['wx0']},{fr['wy0']},{fr['wx1']},{fr['wy1']},{fr['y0']},{fr['h']},"
                          f"\"{row.get('event') or ''}\"\n")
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
    st = F.stats
    print(f"frames A {st['a_frames']} (not on this clock {st['a_unmapped']}, too old {st['a_old']}) B {st['b_frames']}; "
          f"used A {st['a_used']} B {st['b_used']} (median NIS A {med(nis_a)} B {med(nis_b)}); gated out A {st['a_gated']} "
          f"B {st['b_gated']}; candidates {st['acq']}, confirmed {st['confirm_ok']}, not confirmed {st['confirm_fail']}, "
          f"lost {st['lost']}; camera A lines over {', '.join(f'{k} {v}' for k, v in stream.n_via.items()) or '-'} "
          f"(damaged {stream.n_serial_bad}); galvo moves {n_aimed} ({n_coast} without a measurement in that frame); "
          f"median lead {med(leads)} ms; galvo left at {galvo.x:.2f} {galvo.y:.2f}; log {a.log}", file=sys.stderr)
    print(guard.summary() if guard is not None else "jump guard off (--no-jump-guard)", file=sys.stderr)


if __name__ == "__main__":
    main()
