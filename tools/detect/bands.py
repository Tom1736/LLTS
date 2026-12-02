"""Read aimcam_crop -R recordings (dir/bands.bin) and frame-line logs.

bands.bin: records of a 24-byte header (uint32 magic "BAND", uint32 seq, int64 ts_us, uint16 y0,
uint16 h, uint32 flags; little endian) followed by h x 640 raw pixels (before the flicker scaling).
flags: 1 learning, 2 following a target, 4 hint active, 8 band fixed.

usage: python3 bands.py DIR_OR_FILE     (prints a summary)
"""
import os
import sys

import numpy as np

W, H = 640, 400
MAGIC = 0x444E4142
HDR = np.dtype([("magic", "<u4"), ("seq", "<u4"), ("ts", "<i8"), ("y0", "<u2"), ("h", "<u2"), ("flags", "<u4")])
F_LEARN, F_TRACK, F_HINT, F_FIXED = 1, 2, 4, 8


class Band:
    __slots__ = ("seq", "ts", "y0", "h", "flags", "img")

    def __init__(self, seq, ts, y0, h, flags, img):
        self.seq, self.ts, self.y0, self.h, self.flags, self.img = seq, ts, y0, h, flags, img

    def full(self, fill=0):
        """The band placed in a 640x400 frame."""
        f = np.full((H, W), fill, np.uint8)
        f[self.y0:self.y0 + self.h] = self.img
        return f


def read_bands(path):
    """All records of a bands.bin (or of DIR/bands.bin), as a list of Band (img: h x 640 uint8 views)."""
    if os.path.isdir(path):
        path = os.path.join(path, "bands.bin")
    buf = np.fromfile(path, np.uint8)
    out, o = [], 0
    while o + HDR.itemsize <= len(buf):
        hd = buf[o:o + HDR.itemsize].view(HDR)[0]
        if hd["magic"] != MAGIC:
            raise ValueError(f"{path}: bad record at byte {o}")
        n = int(hd["h"]) * W
        if o + HDR.itemsize + n > len(buf):
            break                                          # cut at the end (recorder stopped mid-write)
        img = buf[o + HDR.itemsize:o + HDR.itemsize + n].reshape(int(hd["h"]), W)
        out.append(Band(int(hd["seq"]), int(hd["ts"]), int(hd["y0"]), int(hd["h"]), int(hd["flags"]), img))
        o += HDR.itemsize + n
    return out


def parse_frame_line(line):
    """aimcam_crop frame line -> dict (None for comments). Fields: seq ts ou ov opx mode su sv sst proc locked
    edge m e, k blobs (u v px), then y0 h gain trk tu tv tr flag."""
    if not line or line[0] == "#":
        return None
    p = line.split()
    if p and p[-1].startswith("*"):
        p = p[:-1]
    try:
        d = {"seq": int(p[0]), "ts": int(p[1]), "ou": float(p[2]), "ov": float(p[3]), "opx": int(p[4]),
             "mode": int(p[5]), "su": float(p[6]), "sv": float(p[7]), "sst": int(p[8]), "proc": int(p[9]),
             "locked": int(p[10]), "m": int(p[12])}
        k = int(p[14])
        d["blobs"] = [(float(p[15 + 3 * i]), float(p[16 + 3 * i]), int(p[17 + 3 * i])) for i in range(k)]
        e = 15 + 3 * k
        d.update(y0=int(p[e]), h=int(p[e + 1]), gain=float(p[e + 2]), trk=int(p[e + 3]), tu=float(p[e + 4]),
                 tv=float(p[e + 5]), tr=float(p[e + 6]), unc=int(p[e + 7]))
        return d
    except (IndexError, ValueError):
        return None


def read_frame_lines(path):
    """Frame lines of an aimcam_crop log -> {seq: dict}."""
    out = {}
    with open(path, errors="replace") as f:
        for line in f:
            d = parse_frame_line(line)
            if d:
                out[d["seq"]] = d
    return out


if __name__ == "__main__":
    bs = read_bands(sys.argv[1])
    if not bs:
        sys.exit("no records")
    seqs = np.array([b.seq for b in bs])
    fl = np.array([b.flags for b in bs])
    hs = np.array([b.h for b in bs])
    print(f"{len(bs)} frames, seq {seqs[0]}..{seqs[-1]}, {(bs[-1].ts - bs[0].ts) / 1e6:.1f} s; "
          f"learning {np.sum(fl & F_LEARN > 0)}, following {np.sum(fl & F_TRACK > 0)}, hint {np.sum(fl & F_HINT > 0)}, "
          f"fixed {np.sum(fl & F_FIXED > 0)}; band height median {np.median(hs):.0f} (min {hs.min()}, max {hs.max()}); "
          f"seq mod 4: {np.bincount(seqs % 4, minlength=4).tolist()}")
