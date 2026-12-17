"""Flip-flop guard for the galvo: slows the aim down only while the tracker jumps back and forth.

Seen in practice (e.g. a person stepping into the frame): the stereo match / filter alternates
between two far-apart blobs from frame to frame. At 400 fps that turns the galvo command into a
large square wave of up to 200 Hz, which is the one load that can overheat a cheap galvo (coil
heat from sustained large, fast moves; cheap driver boards often have no power limit).

What counts: only the *requested* aim (before any limiting) is watched. A "big step" is a change of
at least `big_v` volts (largest axis) between two consecutive requests. A "reversal" is a big step
pointing back against the previous big step (negative dot product) no more than `window_ms` after
it. The guard engages once `reversals` reversals fall within `window_ms`, i.e. the aim has gone
there and back several times. One jump (no target -> target, a new object, a bounce) never
engages it: that is one big step, or one reversal.

While engaged the command moves towards the request at most `slew_v_s` volts per second (largest
axis, a straight line in X/Y), so a flip-flop between A and B becomes a small dither between them
and a real move still gets there (100 V/s: across the whole 10 V range in 100 ms). The guard lets go
`release_ms` after the last reversal.

Why it doesn't touch real tracking: a real object moves the aim by ~0.1 V per frame at 400 fps
(10 m/s at 2 m), far below `big_v`; and a real object can't reverse by >= `big_v` several times in
`window_ms`.
"""
import collections
import math


class JumpGuard:
    def __init__(self, big_v=1.0, reversals=3, window_ms=150.0, release_ms=300.0, slew_v_s=100.0):
        self.big_v = big_v
        self.reversals = reversals
        self.window_us = window_ms * 1000
        self.release_us = release_ms * 1000
        self.slew_v_us = slew_v_s / 1e6
        self.prev_req = None            # last requested (x, y)
        self.last_big = None            # (t_us, dx, dy) of the last big step
        self.revs = collections.deque() # times of recent reversals
        self.until = -math.inf          # engaged while t < until
        self.t_last = None              # time of the last call (slew budget)
        self.n_engaged = 0              # times it engaged
        self.n_limited = 0              # commands it changed
        self.engaged_us = 0.0           # total time engaged

    def engaged(self, t_us):
        return t_us < self.until

    def __call__(self, tx, ty, cur_x, cur_y, t_us):
        """Request (tx, ty) at time t_us (us), galvo now at (cur_x, cur_y). Returns the command."""
        if self.prev_req is not None:
            dx, dy = tx - self.prev_req[0], ty - self.prev_req[1]
            if max(abs(dx), abs(dy)) >= self.big_v:
                lb = self.last_big
                if lb is not None and t_us - lb[0] <= self.window_us and dx * lb[1] + dy * lb[2] < 0:
                    self.revs.append(t_us)
                self.last_big = (t_us, dx, dy)
        self.prev_req = (tx, ty)
        while self.revs and t_us - self.revs[0] > self.window_us:
            self.revs.popleft()
        was = self.engaged(t_us)
        if len(self.revs) >= self.reversals:
            if not was:
                self.n_engaged += 1
            self.until = self.revs[-1] + self.release_us
        dt = 0.0 if self.t_last is None else min(max(t_us - self.t_last, 0.0), 10_000.0)
        self.t_last = t_us
        if not self.engaged(t_us):
            return tx, ty
        self.engaged_us += dt
        budget = self.slew_v_us * max(dt, 1.0)
        step = max(abs(tx - cur_x), abs(ty - cur_y))
        if step <= budget:
            return tx, ty
        self.n_limited += 1
        k = budget / step
        return cur_x + (tx - cur_x) * k, cur_y + (ty - cur_y) * k

    def summary(self):
        return (f"jump guard engaged {self.n_engaged}x, {self.engaged_us / 1e6:.2f} s, "
                f"{self.n_limited} commands slowed")


def add_args(ap):
    ap.add_argument("--no-jump-guard", action="store_true",
                    help="don't slow the galvo down when the aim flip-flops between far-apart targets")
    ap.add_argument("--jump-guard", default="1.0,3,150,300,100", metavar="BIG,N,WIN,REL,SLEW",
                    help="flip-flop guard: big step V, reversals N within WIN ms engage it; "
                         "release REL ms after the last reversal; while engaged at most SLEW V/s "
                         "(default 1.0,3,150,300,100)")


def from_args(a):
    if a.no_jump_guard:
        return None
    big, n, win, rel, slew = a.jump_guard.split(",")
    return JumpGuard(float(big), int(n), float(win), float(rel), float(slew))
