"""Fast rig: both cameras stream, the galvo runs a whole plan, spots are matched to moves.

Per run:
  1. Pi 3B (camera A) and Pi 4B (camera B) start  rpicam-raw (8-bit mono) | spotd  (until stopped);
     spotd writes one line per frame and a 32x32 patch around the spot (patches.bin).
  2. Both Pis start gpiomon on GPIO17; the Pi 4 sends a burst of edges on GPIO18 (the sync wire
     goes to GPIO17 on both). Kernel timestamps of the same edges give the Pi 3 -> Pi 4 clock
     mapping. A second burst after the plan gives the drift between the two crystals.
  3. galvod.py runs the plan on the Pi 4 and logs every move in the Pi 4's CLOCK_MONOTONIC.
  4. Cameras and gpiomon are stopped, all files are fetched into the run directory.
Matching (match()): camera A's frame times are mapped into the Pi 4 clock; the latency from a
galvo move to the first frame showing the jump is found per camera from the data; per plan step,
the frames from `settle_ms` after the move until the next move are averaged (median).

Modes: "full" 1280x800 (~130 fps, pixels as in the calibration), "half" 640x400 (~230 fps,
2x subsampled; coordinates are converted to full-resolution pixels: 2*u + 0.5).
"""
import os
import subprocess
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PI4 = ["ssh", "-o", "BatchMode=yes", "-o", "HostName=192.168.1.88", "pi4"]
PI3 = ["ssh", "-o", "BatchMode=yes", "pi3"]
SCP4 = ["scp", "-q", "-o", "HostName=192.168.1.88"]
SCP3 = ["scp", "-q"]
MODES = {"full": (1280, 800, 135), "half": (640, 400, 240)}
MIN_CONTRAST = 20
# 5 rising edges with unique spacing (30, 50, 38, 62, 42 ms), so a missed edge can't shift the pairing
PULSES = ("timeout 0.4 gpioset -c gpiochip0 -t 8ms,22ms,14ms,36ms,10ms,28ms,18ms,44ms,12ms,30ms,0 18=1; "
          "gpioget -c gpiochip0 18 >/dev/null")


def deploy():
    for host, scp, name in ((PI3, SCP3, "pi3"), (PI4, SCP4, "pi4")):
        subprocess.run(host + ["mkdir -p ~/llts/tools/stereo ~/llts/tools/dac ~/llts/fast"], check=True)
        subprocess.run(scp + [f"{HERE}/spotd.c", f"{name}:llts/tools/stereo/"], check=True)
        subprocess.run(host + ["cd ~/llts/tools/stereo && gcc -O2 -Wall -o spotd spotd.c"], check=True)
    subprocess.run(SCP4 + [f"{HERE}/../dac/{f}" for f in ("galvod.py", "gp8403.py", "galvo_state.py", "move.py")]
                   + ["pi4:llts/tools/dac/"], check=True)


def _cam(mode, shutter, ms=0):
    W, H, fps = MODES[mode]
    return (f"cd ~/llts/fast && rm -f spots.txt patches.bin && rpicam-raw -n -t {ms} --mode {W}:{H}:8 "
            f"--width {W} --height {H} --framerate {fps} --shutter {shutter} --gain 1 --awbgains 1,1 "
            f"-o - 2>cam.err | ~/llts/tools/stereo/spotd {W} {H} {W} {MIN_CONTRAST} patches.bin > spots.txt")


def preflight(mode="full", shutter=2000, min_peak=60):
    """1.5 s of frames on both cameras: is the laser spot there and bright enough?"""
    ok, msg = True, []
    procs = [subprocess.run(h + [_cam(mode, shutter, 1500) + " && awk '{n++; if($3>=0){k++; p+=$5; b+=$6}} END{printf \"%d %d %.0f %.0f\", n, k, (k?p/k:0), (k?b/k:0)}' spots.txt"],
                            capture_output=True, text=True) for h in (PI3, PI4)]
    for cam, p in zip("AB", procs):
        try:
            n, k, peak, bg = map(float, p.stdout.split())
        except ValueError:
            ok = False
            msg.append(f"camera {cam}: no frames ({p.stderr.strip()[-200:]})")
            continue
        good = n > 50 and k / n > 0.95 and peak - bg >= min_peak
        ok &= good
        msg.append(f"camera {cam}: {int(n)} frames, spot in {k / max(n, 1):.0%}, peak {peak:.0f} on bg {bg:.0f}"
                   + ("" if good else "  <-- NOT OK"))
    return ok, "\n".join(msg)


def run(plan, out, mode="full", shutter=2000, lead_ms=500, settle_ms=20, analyse=True):
    """plan: [(dac_x, dac_y, dwell_ms, tag)]. Saves everything into out/."""
    os.makedirs(out, exist_ok=True)
    txt = "".join(f"{vx:.4f} {vy:.4f} {dw:g} {tag}\n" for vx, vy, dw, tag in plan)
    open(f"{out}/plan.txt", "w").write(txt)
    open(f"{out}/settings.txt", "w").write(f"mode {mode} shutter_us {shutter} lead_ms {lead_ms}\n")
    mon = "cd ~/llts/fast && rm -f edges.txt && exec gpiomon -c gpiochip0 -b pull-down -e rising -F '%S' 17 > edges.txt"
    bg = [subprocess.Popen(h + [_cam(mode, shutter)]) for h in (PI3, PI4)]
    bg += [subprocess.Popen(h + [mon]) for h in (PI3, PI4)]
    try:
        time.sleep(2.0)                                     # cameras streaming, gpiomon armed
        subprocess.run(PI4 + [PULSES], check=True)
        g = subprocess.run(PI4 + [f"cd ~/llts/tools/dac && python3 galvod.py --lead-ms {lead_ms}"],
                           input=txt.encode(), capture_output=True)
        open(f"{out}/galvo.txt", "wb").write(g.stdout)
        if g.returncode:
            raise RuntimeError(f"galvod failed: {g.stderr.decode()[-500:]}")
        subprocess.run(PI4 + [PULSES], check=True)
        time.sleep(0.3)
    finally:
        for h in (PI3, PI4):
            subprocess.run(h + ["pkill -INT -x rpicam-raw; pkill -x gpiomon; sleep 0.5"])
        for p in bg:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
    for cam, scp, name in (("A", SCP3, "pi3"), ("B", SCP4, "pi4")):
        for f in ("spots.txt", "patches.bin", "edges.txt", "cam.err"):
            subprocess.run(scp + [f"{name}:llts/fast/{f}", f"{out}/{f.replace('.', f'_{cam}.', 1)}"], check=True)
    return match(out, settle_ms) if analyse else None


# ---------------------------------------------------------------------------------- matching
def load_spots(path, mode):
    a = np.loadtxt(path, ndmin=2)
    if mode == "half":
        ok = a[:, 2] >= 0
        a[ok, 2:4] = 2 * a[ok, 2:4] + 0.5
    # Frames reach spotd in bursts through the pipe, so the read time jitters by several ms.
    # The sensor runs at a fixed period: rebuild frame times from the frame index, anchored on the
    # lower envelope of the read times (the frames that were read without waiting).
    idx, t = a[:, 0], a[:, 1]
    b = np.polyfit(idx, t, 1)[0]
    for _ in range(3):
        r = t - b * idx
        low = r < np.percentile(r, 5) + 200
        b = np.polyfit(idx[low], t[low], 1)[0]
    a[:, 1] = b * idx + np.percentile(t - b * idx, 1)
    return a        # idx t_us u v peak bg area sat


def load_galvo(path):
    rows = [l.split() for l in open(path) if l.strip()]
    return [(int(r[0]), int(r[1]), int(r[2]), float(r[3]), float(r[4]), r[5]) for r in rows]


def _bursts(t, gap=300e3):
    return np.split(t, np.where(np.diff(t) > gap)[0] + 1)


def _burst_offset(a, b, tol=300.0):
    """Offset b - a that pairs the most edges of one burst within tol us."""
    best = (0, None)
    for c in [bj - ai for ai in a[:4] for bj in b[:4]]:
        d = np.abs(b[None, :] - (a[:, None] + c)).min(1)
        n = int((d < tol).sum())
        if n > best[0]:
            best = (n, float(np.median((b[np.abs(b[None, :] - (a[:, None] + c)).argmin(1)] - a)[d < tol])))
    return best


def clock_map(edges_A, edges_B):
    """Linear map Pi 3 clock -> Pi 4 clock (us) from the same GPIO edges seen by both Pis:
    one offset per burst (start and end of the run), a straight line through them."""
    a = np.atleast_1d(np.loadtxt(edges_A)) * 1e6
    b = np.atleast_1d(np.loadtxt(edges_B)) * 1e6
    ba, bb = _bursts(a), _bursts(b)
    if len(ba) != len(bb):
        raise RuntimeError(f"sync bursts differ: {len(ba)} on the Pi 3, {len(bb)} on the Pi 4")
    pts = []
    for x, y in zip(ba, bb):
        n, off = _burst_offset(x, y)
        if n >= 3:
            pts.append((x.mean(), off, n))
    if not pts:
        raise RuntimeError("no sync burst could be matched")
    pts = np.array(pts)
    drift = 0.0 if len(pts) < 2 else (pts[-1, 1] - pts[0, 1]) / (pts[-1, 0] - pts[0, 0])
    t0, o0 = pts[0, 0], pts[0, 1]
    return (lambda t: np.asarray(t, float) + o0 + drift * (np.asarray(t, float) - t0)), dict(
        n_edges=int(pts[:, 2].sum()), bursts=len(pts), drift_ppm=drift * 1e6, offset_s=o0 / 1e6, resid_us=0.0)


def find_latency(t, u, v, moves_us, lo=-20e3, hi=150e3):
    """Delay (us) from galvo move start to the first frame that shows the jump."""
    ok = u >= 0
    t, u, v = t[ok], u[ok], v[ok]
    jump = np.hypot(np.diff(u), np.diff(v)) > 2.0
    tj = t[1:][jump]
    d = (tj[:, None] - np.asarray(moves_us, float)[None, :]).ravel()
    d = d[(d > lo) & (d < hi)]
    if not len(d):
        return np.nan, 0
    h, e = np.histogram(d, bins=np.arange(lo, hi + 1000, 1000))
    c = e[np.argmax(h)] + 500
    near = d[np.abs(d - c) < 3000]
    return float(np.median(near)), int(len(near))


def match(out, settle_ms=20):
    mode = open(f"{out}/settings.txt").read().split()[1]
    g = load_galvo(f"{out}/galvo.txt")
    steps = [s for s in g if s[5] != "park"]
    moves = [s[1] for s in g]
    res = {"steps": steps}
    to_B, info = clock_map(f"{out}/edges_A.txt", f"{out}/edges_B.txt")
    res["clock"] = info
    for cam in "AB":
        sp = load_spots(f"{out}/spots_{cam}.txt", mode)
        t = to_B(sp[:, 1]) if cam == "A" else sp[:, 1].astype(float)
        lat, nlat = find_latency(t, sp[:, 2], sp[:, 3], moves)
        per = []
        for i, s in enumerate(steps):
            t_from = s[2] + lat + settle_ms * 1e3
            t_to = g[i + 1][1] + lat - 2e3 if i + 1 < len(g) else s[2] + lat + 1e5
            sel = (t >= t_from) & (t <= t_to) & (sp[:, 2] >= 0)
            if sel.sum():
                per.append((np.median(sp[sel, 2]), np.median(sp[sel, 3]), sp[sel, 2].std(), sp[sel, 3].std(),
                            int(sel.sum()), np.median(sp[sel, 4])))
            else:
                per.append((np.nan, np.nan, np.nan, np.nan, 0, np.nan))
        res[cam] = np.array(per)
        res[f"latency_{cam}_ms"] = lat / 1e3
        res[f"latency_n_{cam}"] = nlat
        res[f"fps_{cam}"] = (len(t) - 1) / (t[-1] - t[0]) * 1e6
        res[f"lost_{cam}"] = int((sp[:, 2] < 0).sum())
        res[f"t_{cam}"] = t
        res[f"track_{cam}"] = sp
    return res


def summary(res):
    s = [f"clock Pi 3 -> Pi 4: {res['clock']['bursts']} bursts, {res['clock']['n_edges']} edges, "
         f"offset {res['clock']['offset_s']:+.4f} s, drift {res['clock']['drift_ppm']:+.1f} ppm"]
    for cam in "AB":
        per = res[cam]
        s.append(f"camera {cam}: {res[f'fps_{cam}']:.1f} fps, latency {res[f'latency_{cam}_ms']:.1f} ms "
                 f"({res[f'latency_n_{cam}']} jumps), frames without spot {res[f'lost_{cam}']}, steps with >=3 frames "
                 f"{int((per[:, 4] >= 3).sum())}/{len(per)}, median peak {np.nanmedian(per[:, 5]):.0f}")
    return "\n".join(s)
