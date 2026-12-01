"""Pair the frames of two synced cameras: this Pi's aimcam lines with the peer's (UDP).

Both aimcams lock their frames to the same reference pulse (framesync.h) and label each frame
with (edge_rt_us, m): frame m after the reference edge at CLOCK_REALTIME edge_rt_us. The same
physical frame has the same m on both Pis and edge times that differ only by the Pis' clock
offset (NTP, a few ms); edges are 100 ms apart. So two frames pair if both are locked, have the
same m, and their edge times are within MATCH_US.

Usage:
    p = Pairer(port)                 # peer runs: aimcam -u <this host>:<port>
    p.poll()                         # read what arrived over UDP; call often
    p.add_peer(frame)                # a peer frame from another link (serial), frame["via"] = its name
    for own, peer in p.add_own(frame): ...
Frames are dicts from parse_line(). Unpaired frames are dropped after KEEP_US.
"""
import collections
import socket
import time

MATCH_US = 50_000
KEEP_US = 500_000
FIELDS = ("seq", "ts", "ou", "ov", "opx", "mode", "su", "sv", "sst", "proc", "locked", "edge", "m", "e_us")
TYPES = (int, int, float, float, int, int, float, float, int, int, int, int, int, float)


def parse_line(line):
    """An aimcam frame line as a dict, or None for comments and short lines."""
    if line.startswith("#"):
        return None
    f = line.split()
    if len(f) < 10:
        return None
    d = {k: t(v) for k, t, v in zip(FIELDS, TYPES, f)}
    d.setdefault("locked", 0)
    d.setdefault("edge", -1)
    d.setdefault("m", -1)
    # aimcam -k: " k u v px u v px ..." after e_us, the k darkest blobs (640x400 px)
    d["cands"] = []
    if len(f) > len(FIELDS):
        try:
            k = int(f[len(FIELDS)])
            c = f[len(FIELDS) + 1:len(FIELDS) + 1 + 3 * k]
            d["cands"] = [(float(c[3 * i]), float(c[3 * i + 1]), int(c[3 * i + 2])) for i in range(len(c) // 3)]
        except ValueError:
            pass
    return d


def _now_us():
    return time.monotonic_ns() // 1000


class Pairer:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))
        self.sock.setblocking(False)
        self.own = collections.deque()
        self.peer = collections.deque()
        self.ready = []                  # pairs found while polling
        self.n_peer = self.n_pairs = self.own_dropped = self.peer_dropped = self.n_dup = 0
        self.n_via = collections.Counter()          # peer frames by the link that brought them first
        self.seen = collections.deque(maxlen=64)   # (seq, ts) of the last peer frames, for duplicates

    @staticmethod
    def _match(a, b):
        return a["locked"] and b["locked"] and a["m"] == b["m"] >= 0 and abs(a["edge"] - b["edge"]) < MATCH_US

    def _expire(self, now):
        while self.own and now - self.own[0]["recv"] > KEEP_US:
            self.own.popleft()
            self.own_dropped += 1
        while self.peer and now - self.peer[0]["recv"] > KEEP_US:
            self.peer.popleft()
            self.peer_dropped += 1

    def poll(self):
        while True:
            try:
                data = self.sock.recv(512)
            except BlockingIOError:
                break
            try:
                fr = parse_line(data.decode(errors="replace"))
            except ValueError:
                continue
            if fr is not None:
                fr["via"] = "udp"
                self.add_peer(fr)
        self._expire(_now_us())

    def add_peer(self, fr):
        """A peer frame from any link (UDP, serial). The same frame arriving over a second link
        is dropped, so the peer may send over both and the faster one wins."""
        key = (fr["seq"], fr["ts"])
        if key in self.seen:
            self.n_dup += 1
            return
        self.seen.append(key)
        self.n_via[fr.get("via", "?")] += 1
        fr["recv"] = _now_us()
        self.n_peer += 1
        for i, o in enumerate(self.own):
            if self._match(o, fr):
                del self.own[i]
                self.ready.append((o, fr))
                self.n_pairs += 1
                break
        else:
            self.peer.append(fr)

    def add_own(self, fr):
        """Add one of this Pi's frames; returns the pairs completed so far (own, peer)."""
        fr["recv"] = _now_us()
        for i, p in enumerate(self.peer):
            if self._match(fr, p):
                del self.peer[i]
                self.ready.append((fr, p))
                self.n_pairs += 1
                break
        else:
            self.own.append(fr)
        return self.take()

    def take(self):
        """The pairs completed since the last call (by poll() or add_own())."""
        out, self.ready = self.ready, []
        return out
