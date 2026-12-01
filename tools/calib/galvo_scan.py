#!/usr/bin/env python3
"""Step the galvo through a grid of DAC voltages and record where each camera sees the laser spot.

Runs on the PC. Opens three ssh sessions: tools/dac/galvo_move.py --serve on the Pi 4B (DAC),
and tools/track/spot streaming on every camera Pi. For each grid point: move, wait until
galvo_move answers (it has settled), drop the frames that may have been exposed before that,
then take the median of the next --frames spot positions per camera.

Frames are matched by the time they arrive on the PC, so no clock is shared between the Pis:
a frame counts if it arrived more than --skip frame periods after the move was acknowledged.

Needs the ssh aliases pi3 and pi4 (key login) and on both Pis ~/llts/tools/track/spot (built)
and on the Pi 4B ~/llts/tools/dac/galvo_move.py + gp8403.py.

usage: galvo_scan.py [--x 4:6:3] [--y 4:6:3] [--frames 8] [--cams pi3,pi4] [--out scan.csv]
                     [--park 5,5] [--spot-args "-e 10"]
  --x/--y lo:hi:n   n evenly spaced DAC voltages from lo to hi (0..10 V; 5 = galvo centre)
Output CSV: dac_x,dac_y,cam,u,v,n,std_u,std_v  (u = v = nan if the spot wasn't found)
"""
import argparse
import math
import queue
import statistics
import subprocess
import sys
import threading
import time

GALVO_HOST = "pi4"
GALVO_CMD = "cd ~/llts/tools/dac && exec python3 -u galvo_move.py --serve --settle 30"
SPOT_CMD = "cd ~/llts/tools/track && exec ./spot -n 0 {args}"


def grid(spec):
    lo, hi, n = spec.split(":")
    lo, hi, n = float(lo), float(hi), int(n)
    if n < 1 or not (0 <= lo <= 10 and 0 <= hi <= 10):
        raise argparse.ArgumentTypeError("lo:hi:n with 0 <= lo, hi <= 10 and n >= 1")
    return [lo] if n == 1 else [lo + (hi - lo) * i / (n - 1) for i in range(n)]


class SpotStream:
    """spot -n 0 on one Pi over ssh. Every frame line goes into a queue with its arrival time."""

    def __init__(self, host, args):
        self.host = host
        self.q = queue.Queue()
        self.header = []
        self.p = subprocess.Popen(["ssh", host, SPOT_CMD.format(args=args)], stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            t = time.monotonic()
            if line.startswith("#"):
                self.header.append(line.strip())
                continue
            f = line.split()
            if len(f) == 10:
                self.q.put((t, float(f[2]), float(f[3]), int(f[8])))
        self.q.put(None)

    def drain(self):
        while True:
            try:
                if self.q.get_nowait() is None:
                    raise RuntimeError(f"{self.host}: spot stopped: {self.p.stderr.read()}")
            except queue.Empty:
                return

    def take(self, after, n, timeout=3.0):
        """The next n frames that arrived after `after` (PC time). Returns [(u, v, status)]."""
        out, end = [], time.monotonic() + timeout
        while len(out) < n:
            try:
                item = self.q.get(timeout=max(0.01, end - time.monotonic()))
            except queue.Empty:
                raise RuntimeError(f"{self.host}: no frames for {timeout} s")
            if item is None:
                raise RuntimeError(f"{self.host}: spot stopped: {self.p.stderr.read()}")
            if item[0] > after:
                out.append(item[1:])
        return out

    def close(self):
        self.p.terminate()
        # spot dies on SIGPIPE at its next frame; make sure it releases the camera
        subprocess.run(["ssh", self.host, "pkill -x spot"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class GalvoServer:
    def __init__(self):
        self.p = subprocess.Popen(["ssh", GALVO_HOST, GALVO_CMD], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True, bufsize=1)
        line = self.p.stdout.readline().split()
        if not line or line[0] != "ready":
            raise RuntimeError(f"galvo_move didn't start: {line} {self.p.stderr.read()}")
        self.pos = (float(line[1]), float(line[2]))

    def move(self, x, y):
        self.p.stdin.write(f"{x:.4f} {y:.4f}\n")
        self.p.stdin.flush()
        line = self.p.stdout.readline().split()
        if not line or line[0] != "ok":
            raise RuntimeError(f"galvo move to {x} {y} failed: {line}")
        return time.monotonic()

    def close(self):
        try:
            self.p.stdin.write("q\n")
            self.p.stdin.flush()
            self.p.wait(5)
        except (OSError, subprocess.TimeoutExpired):
            self.p.terminate()


def summarize(frames):
    ok = [(u, v) for u, v, s in frames if s == 0]
    if not ok:
        return math.nan, math.nan, 0, math.nan, math.nan
    us, vs = [f[0] for f in ok], [f[1] for f in ok]
    sd = (lambda a: statistics.pstdev(a)) if len(ok) > 1 else (lambda a: 0.0)
    return statistics.median(us), statistics.median(vs), len(ok), sd(us), sd(vs)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--x", type=grid, default=grid("4:6:3"))
    ap.add_argument("--y", type=grid, default=grid("4:6:3"))
    ap.add_argument("--frames", type=int, default=8)
    ap.add_argument("--skip", type=float, default=2, help="frame periods to drop after each move")
    ap.add_argument("--cams", default="pi3,pi4")
    ap.add_argument("--spot-args", default="-e 10 -f 60")
    ap.add_argument("--park", default="5,5", help="DAC X,Y to return to at the end")
    ap.add_argument("--out", default="galvo_scan.csv")
    a = ap.parse_args()
    park = tuple(float(v) for v in a.park.split(","))

    cams = [SpotStream(h, a.spot_args) for h in a.cams.split(",")]
    galvo = None
    rows = []
    try:
        galvo = GalvoServer()
        print(f"galvo at {galvo.pos[0]:.2f} {galvo.pos[1]:.2f}; waiting for cameras", file=sys.stderr)
        for c in cams:
            c.take(0, 3)                         # stream is up
            print(f"  {c.host}: {c.header[0] if c.header else ''}", file=sys.stderr)
        period = 1 / 60
        # serpentine order, so the galvo never has to jump across the field
        pts = [(x, y) for j, y in enumerate(a.y) for x in (a.x if j % 2 == 0 else a.x[::-1])]
        print("dac_x dac_y  " + "  ".join(f"{c.host:>22}" for c in cams), file=sys.stderr)
        for x, y in pts:
            t = galvo.move(x, y)
            res = []
            for c in cams:
                r = summarize(c.take(t + a.skip * period, a.frames))
                rows.append((x, y, c.host) + r)
                res.append(f"{r[0]:8.2f} {r[1]:7.2f} ({r[2]:2d})" if r[2] else f"{'not found':>22}")
            print(f"{x:5.2f} {y:5.2f}  " + "  ".join(res), file=sys.stderr)
        galvo.move(*park)
    finally:
        if galvo:
            galvo.close()
        for c in cams:
            c.close()
    with open(a.out, "w") as f:
        f.write("dac_x,dac_y,cam,u,v,n,std_u,std_v\n")
        for r in rows:
            f.write("%.4f,%.4f,%s,%.3f,%.3f,%d,%.3f,%.3f\n" % r)
    print(f"wrote {len(rows)} rows to {a.out}", file=sys.stderr)


if __name__ == "__main__":
    main()
