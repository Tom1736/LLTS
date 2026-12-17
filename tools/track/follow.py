#!/usr/bin/env python3
"""Single-camera aiming: keep the laser spot on a dark object (e.g. an apple). Runs on the Pi 4B.

Starts ./aimcam (same folder), which prints per frame the dark object and the laser spot, both
in 640x400 px of the Pi 4B camera. The galvo is moved through tools/dac/galvo_move.py, so every
DAC write goes through gp8403.py and its caps.

Model (image space, no stereo needed):  spot = offset + G * dac
  G       2x2, px per DAC volt, measured with tools/calib/galvo_scan.py. It doesn't depend on
          the distance, so one measurement at any wall holds everywhere.
  offset  where DAC 0/0 would put the spot. It depends on how the laser sits in its clips
          (changes each time it is put in) and on the distance; it is estimated all the time:
          offset <- offset + alpha * (spot - G * dac_at_exposure - offset)
Aim:  dac = G^-1 * (object - offset), clamped to --range, at most --max-step V per frame.
When the spot can't be seen, the last offset is kept; when the object can't be seen, the galvo
holds. So the loop needs no calibration at start beyond G: it learns the offset from the
first frame that shows the spot.

The object must be out of view for the first second (aimcam learns the background).
Laser safety: the beam follows the object, so keep faces out of the area the galvo can reach.

Second camera (--peer PORT): the Pi 3B runs  aimcam -u <Pi 4B>:PORT  and its frame lines are paired
with this Pi's frames (stereo_pair.py: same reference edge and frame number, both cameras locked
to the shared pulse). Pairs are logged to --pairs; the aiming still uses this camera only.
--no-aim: track and pair, but never move the galvo (for tests).

usage: follow.py [--duration S] [--range LO,HI] [--alpha A] [--max-step V] [--log file.csv]
                 [--G du_dX,du_dY,dv_dX,dv_dY] [--peer PORT] [--pairs file.csv] [--no-aim]
                 [-- aimcam options]
"""
import argparse
import bisect
import os
import re
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "dac"))
from galvo_move import Galvo, read_pos  # noqa: E402
from stereo_pair import Pairer, parse_line  # noqa: E402

# Pi 4B camera, wall at 0.5 m, 2026-12-01 (galvo_scan.py, 3x3 at 4.5..5.5 V), in 1280x800 px/V.
# DAC "X" moves the spot vertically in the image, "Y" horizontally (as wired).
G_FULL = (1.33, -66.30, -64.77, 2.12)      # du/dX, du/dY, dv/dX, dv/dY
LINE_US = 1530 / 192.0                     # one sensor line; in 640x400 one output row = one line


def _exit(signum, frame):
    raise SystemExit(128 + signum)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--duration", type=float, default=0, help="seconds after the background is learned (0 = Ctrl-C)")
    ap.add_argument("--range", default="0,10.0", help="DAC limits, V (default: the DAC's whole 0-10 V range)")
    ap.add_argument("--alpha", type=float, default=0.3, help="offset filter per frame with the spot visible")
    ap.add_argument("--max-step", type=float, default=1.0, help="largest DAC change per frame, V")
    ap.add_argument("--G", default=",".join(str(v / 2) for v in G_FULL), help="px/V in 640x400 px")
    ap.add_argument("--log", default="follow.csv")
    ap.add_argument("--peer", type=int, default=0, help="UDP port for the second camera's frame lines")
    ap.add_argument("--pairs", default="pairs.csv")
    ap.add_argument("--no-aim", action="store_true", help="never move the galvo")
    ap.add_argument("aimcam", nargs="*", help="options passed to aimcam (after --)")
    a = ap.parse_args()
    lo, hi = (float(v) for v in a.range.split(","))
    if not 0 <= lo < hi <= 10:
        ap.error("--range must lie within 0..10")
    g11, g12, g21, g22 = (float(v) for v in a.G.split(","))
    det = g11 * g22 - g12 * g21
    inv = (g22 / det, -g12 / det, -g21 / det, g11 / det)

    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _exit)
    cam = subprocess.Popen([os.path.join(HERE, "aimcam")] + a.aimcam, stdout=subprocess.PIPE, text=True, bufsize=1)
    if a.no_aim:
        class _Hold:                       # galvo stays where it is; nothing is written
            def __init__(self):
                self.x, self.y = read_pos()

            def close(self):
                pass
        galvo = _Hold()
    else:
        galvo = Galvo()
    pairer = Pairer(a.peer) if a.peer else None
    plog = None
    if pairer:
        plog = open(a.pairs, "w")
        plog.write("edge_us,m,d_edge_us,seq,ts_us,obj_u,obj_v,obj_px,spot_u,spot_v,spot_status,"
                   "p_seq,p_obj_u,p_obj_v,p_obj_px,p_spot_u,p_spot_v,p_spot_status,peer_lag_us\n")
    n_pairs_print, peer_lags = 0, []
    hist_t, hist_xy = [time.monotonic_ns() // 1000], [(galvo.x, galvo.y)]   # DAC history for exposure lookup
    expo_us = 0.0
    off = None
    t_start = t_print = None
    n = n_obj = n_spot = n_both = 0
    err_sum = 0.0
    log = open(a.log, "w")
    log.write("seq,ts_us,obj_u,obj_v,obj_px,spot_u,spot_v,spot_status,off_u,off_v,dac_x,dac_y,proc_us,lag_us\n")
    try:
        for line in cam.stdout:
            if line.startswith("#"):
                print(line.rstrip(), file=sys.stderr)
                m = re.search(r"\(([\d.]+) ms\)", line)
                if m:
                    expo_us = float(m.group(1)) * 1000
                continue
            fr = parse_line(line)
            if fr is None:
                continue
            now = time.monotonic_ns() // 1000
            if t_start is None:
                t_start = t_print = now
                print(f"following; galvo at {galvo.x:.2f} {galvo.y:.2f}; bring the object in", file=sys.stderr)
            seq, ts = fr["seq"], fr["ts"]
            ou, ov, opx, mode = fr["ou"], fr["ov"], fr["opx"], fr["mode"]
            su, sv, sst, proc = fr["su"], fr["sv"], fr["sst"], fr["proc"]
            n += 1
            if pairer:
                pairer.poll()
                for o, p in pairer.add_own(fr):
                    lag_p = p["recv"] - o["ts"]
                    peer_lags.append(lag_p)
                    plog.write(f"{o['edge']},{o['m']},{p['edge'] - o['edge']},{o['seq']},{o['ts']},"
                               f"{o['ou']:.2f},{o['ov']:.2f},{o['opx']},{o['su']:.3f},{o['sv']:.3f},{o['sst']},"
                               f"{p['seq']},{p['ou']:.2f},{p['ov']:.2f},{p['opx']},{p['su']:.3f},{p['sv']:.3f},"
                               f"{p['sst']},{lag_p}\n")

            if sst == 0:
                # DAC in effect while the spot's row was exposed
                t_exp = ts + sv * LINE_US - expo_us / 2
                dx, dy = hist_xy[max(0, bisect.bisect_right(hist_t, t_exp) - 1)]
                mu = su - (g11 * dx + g12 * dy)
                mv = sv - (g21 * dx + g22 * dy)
                if off is None:
                    corners = [(mu + g11 * x + g12 * y, mv + g21 * x + g22 * y) for x in (lo, hi) for y in (lo, hi)]
                    print("laser reaches about u %.0f..%.0f, v %.0f..%.0f (640x400; object must stay inside)" % (
                        min(c[0] for c in corners), max(c[0] for c in corners),
                        min(c[1] for c in corners), max(c[1] for c in corners)), file=sys.stderr)
                off = (mu, mv) if off is None else (off[0] + a.alpha * (mu - off[0]), off[1] + a.alpha * (mv - off[1]))
                n_spot += 1
            if mode:
                n_obj += 1
                if sst == 0:
                    n_both += 1
                    err_sum += ((ou - su) ** 2 + (ov - sv) ** 2) ** 0.5
            if mode and off is not None and not a.no_aim:
                eu, ev = ou - off[0], ov - off[1]
                tx = min(max(inv[0] * eu + inv[1] * ev, lo), hi)
                ty = min(max(inv[2] * eu + inv[3] * ev, lo), hi)
                step = max(abs(tx - galvo.x), abs(ty - galvo.y))
                if step > a.max_step:
                    k = a.max_step / step
                    tx, ty = galvo.x + (tx - galvo.x) * k, galvo.y + (ty - galvo.y) * k
                if step > 0.002:
                    galvo.move(tx, ty)
                    hist_t.append(time.monotonic_ns() // 1000)
                    hist_xy.append((galvo.x, galvo.y))
                    if len(hist_t) > 400:
                        del hist_t[:200], hist_xy[:200]
            lag = time.monotonic_ns() // 1000 - ts
            log.write(f"{seq},{ts},{ou:.2f},{ov:.2f},{opx},{su:.3f},{sv:.3f},{sst},"
                      f"{off[0] if off else float('nan'):.2f},{off[1] if off else float('nan'):.2f},"
                      f"{galvo.x:.4f},{galvo.y:.4f},{proc},{lag}\n")

            if now - t_print > 500000:
                t_print = now
                obj = f"object {ou:6.1f} {ov:6.1f} ({opx:4d} px)" if mode else "object  -- not seen --     "
                spot = f"spot {su:6.1f} {sv:6.1f}" if sst == 0 else f"spot   -- ({sst}) --  "
                miss = f"miss {((ou - su) ** 2 + (ov - sv) ** 2) ** 0.5:5.1f} px" if mode and sst == 0 else ""
                pr = ""
                if pairer:
                    lags = sorted(peer_lags[-50:])
                    pr = (f"  | pairs {pairer.n_pairs - n_pairs_print:3d}/0.5s"
                          + (f", 3B lag {lags[len(lags) // 2] / 1000:4.1f} ms" if lags else ", no 3B frames"))
                    n_pairs_print = pairer.n_pairs
                print(f"{obj}  {spot}  dac {galvo.x:5.2f} {galvo.y:5.2f}  lag {lag / 1000:4.1f} ms  {miss}{pr}",
                      file=sys.stderr, flush=True)
            if a.duration and now - t_start > a.duration * 1e6:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cam.terminate()
        cam.wait()
        galvo.close()
        log.close()
        if plog:
            plog.close()
    print(f"{n} frames: object in {n_obj}, spot in {n_spot}, both in {n_both}"
          + (f", mean miss {err_sum / n_both:.1f} px (640x400)" if n_both else "")
          + f"; galvo left at {galvo.x:.2f} {galvo.y:.2f}; log {a.log}", file=sys.stderr)
    if pairer:
        lags = sorted(peer_lags)
        print(f"second camera: {pairer.n_peer} frames received, {pairer.n_pairs} paired, unpaired own "
              f"{pairer.own_dropped}, unpaired peer {pairer.peer_dropped}"
              + (f", 3B lag median {lags[len(lags) // 2] / 1000:.1f} ms, 95% {lags[95 * len(lags) // 100] / 1000:.1f} ms"
                 if lags else "") + f"; pairs {a.pairs}", file=sys.stderr)


if __name__ == "__main__":
    main()
