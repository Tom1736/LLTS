"""Reference implementation of aimcam's -T detector in Python, for working on it offline with
recorded frames (aimcam -W). Gives the same blobs as aimcam -T -V 1 / -V 2 (checked with
aimcam -P on the same frames, see docs/detection-dev.md).

  v1  track.c's rule, as it ran until 2026-12-01: a pixel is dark below RATIO % of its
      background; background whose threshold is below THR_MIN, and everything within MASK_R of a
      bright background pixel (the laser where the galvo was parked while the background was
      learned), is ignored. A blob (4-connected) needs NMIN dark pixels and an average below
      DARK_MAX of its thresholds.
  v2  v1 plus, in this order:
      - fill: the background under the bright mask is estimated from the wall around it
        (mean of the unmasked background within FILL_R), instead of being switched off; the
        ball passing there was invisible.
      - size cap: blobs over NMAX pixels (hand, arm, a ball merged with a shadow) are rejected.
      - laser: a blob with a dark pixel within SPOT_R of the laser spot needs only SPOT_NMIN
        pixels (the spot and its glow cover part of the ball).
      - cores: a second pass at CORE_RATIO % finds the very dark ball where at RATIO % it is
        joined to a soft shadow (the joined blob is too big, or not dark enough on average).
        Its blobs are added where pass 1 has none within MERGE_R.
      - streaks: only if passes 1 and 2 found nothing, a third pass at STREAK_RATIO % looks for
        a fast ball smeared over its path during the exposure: a capsule ~30 % darker than the
        wall, STREAK_W wide, at most STREAK_LMAX long.
  v3  v2 for distance (aimcam_crop since 2026-12-02): the ball at 2-3 m is only ~30-70 px.
      - ratios above the sensor's black level BLACK (thr = BLACK + (bg - BLACK) * RATIO %), also
        in the darkness test; blind only where the background is less than SIG_MIN above black
        (v2: below 30, half of a dim wall).
      - blobs need V3_NMIN px (cores V3_CORE_NMIN) instead of 300 / 150, and an average below
        V3_DARK_MAX of their thresholds (above black).
      Measured on recordings/ball_20261202 (ball on a string, 0.5-2.5 m): ball among the blobs in
      77-98 % of frames at every distance; v2 0 % beyond 1.5 m.

Blobs: (u, v, n, darkness, kind), kind 1/2/3 = pass; darkest first, at most k.
usage as a tool:
  detect_ref.py <frames dir> [seq ...]                  v1 and v2 blobs of recorded frames
  detect_ref.py check <frames dir> <replay.txt> <1|2>   compare with aimcam: replay.txt from
        tools/track/replay.sh <frames dir> -V <1|2> on a Pi; every frame must give the same blobs
"""
import os
import sys

import numpy as np
from scipy import ndimage

# v1 (aimcam -T)
RATIO, THR_MIN, NMIN, BRIGHT, MASK_R = 50, 15, 300, 200, 8
DARK_MAX = float(np.float32(0.7))          # aimcam's dark_max is a float (0.7f)
# v2
FILL_R = 20
NMAX = 3000
SPOT_R, SPOT_NMIN = 30, 150
CORE_RATIO, CORE_THR_MIN, CORE_NMIN, CORE_SPOT_NMIN, MERGE_R = 35, 10, 150, 75, 15
STREAK_RATIO, STREAK_NMIN, STREAK_NMAX = 80, 300, 4000
STREAK_ELONG, STREAK_W, STREAK_LMAX, STREAK_FILL, STREAK_CONTRAST = 2.0, (18, 40), 100, (0.7, 1.2), 6.0
# v3 (aimcam_crop)
BLACK, SIG_MIN, V3_NMIN, V3_CORE_NMIN = 4, 10, 12, 8
V3_DARK_MAX = float(np.float32(0.8))


def box_sum(a, r):
    """Sum over the (2r+1)^2 window around each pixel, clipped at the frame edge (integral image,
    as aimcam does it)."""
    h, w = a.shape
    s = np.zeros((h + 1, w + 1), np.int64)
    s[1:, 1:] = a.cumsum(0).cumsum(1)
    y0 = np.clip(np.arange(h) - r, 0, h)[:, None]
    y1 = np.clip(np.arange(h) + r + 1, 0, h)[:, None]
    x0 = np.clip(np.arange(w) - r, 0, w)[None, :]
    x1 = np.clip(np.arange(w) + r + 1, 0, w)[None, :]
    return s[y1, x1] - s[y0, x1] - s[y1, x0] + s[y0, x0]


class Background:
    """Threshold maps from a learned background (aimcam make_thresholds)."""

    def __init__(self, bg, version=2):
        bg = np.asarray(bg, np.int64)
        bright = bg >= BRIGHT
        near = ndimage.maximum_filter(bright.astype(np.uint8), size=2 * MASK_R + 1, mode="constant") > 0
        self.near = near
        self.black = BLACK if version >= 3 else 0
        if version >= 2:
            valid = (~near).astype(np.int64)
            cnt = box_sum(valid, FILL_R)
            tot = box_sum(bg * valid, FILL_R)
            filled = np.where(cnt > 0, (tot + cnt // 2) // np.maximum(cnt, 1), bg)
            self.bg = np.where(near & (cnt > 0), filled, bg)
            off = near & (cnt == 0)                     # no wall within FILL_R: still off
        else:
            self.bg = bg
            off = near
        if version >= 3:
            sig = self.bg - BLACK
            blind = off | (sig < SIG_MIN)
            self.thr = np.where(blind, 0, BLACK + sig * RATIO // 100)
            self.thr2 = np.where(blind, 0, BLACK + sig * CORE_RATIO // 100)
        else:
            t1 = self.bg * RATIO // 100
            self.thr = np.where(off | (t1 < THR_MIN), 0, t1)
            t2 = self.bg * CORE_RATIO // 100
            self.thr2 = np.where(off | (t2 < CORE_THR_MIN), 0, t2)
        self.thr3 = np.where(self.thr > 0, self.bg * STREAK_RATIO // 100, 0)
        self.version = version


def _blobs(img, thr, spot, nmin, spot_nmin, nmax, black=0, dark_max=DARK_MAX):
    dark = img < thr
    lab, n = ndimage.label(dark)
    if n == 0:
        return []
    idx = np.arange(1, n + 1)
    one = np.ones_like(lab)
    cnt = ndimage.sum_labels(one, lab, idx)
    sp = ndimage.sum_labels(img, lab, idx)
    st = ndimage.sum_labels(thr, lab, idx)
    yy, xx = np.indices(img.shape)
    sx = ndimage.sum_labels(xx, lab, idx)
    sy = ndimage.sum_labels(yy, lab, idx)
    if spot is not None:
        zone = (xx - spot[0]) ** 2 + (yy - spot[1]) ** 2 <= SPOT_R ** 2
        touch = ndimage.sum_labels(zone.astype(np.int64), lab, idx) > 0
    else:
        touch = np.zeros(n, bool)
    out = []
    for i in range(n):
        need = spot_nmin if (spot_nmin and touch[i] and spot_nmin < nmin) else nmin
        if cnt[i] < need or (nmax and cnt[i] > nmax):
            continue
        if sp[i] - cnt[i] * black >= (st[i] - cnt[i] * black) * dark_max:
            continue
        out.append([sx[i] / cnt[i], sy[i] / cnt[i], int(cnt[i]), int(st[i] - sp[i])])
    return out


def _streaks(img, b):
    dark = img < b.thr3
    lab, n = ndimage.label(dark)
    out = []
    for i, sl in enumerate(ndimage.find_objects(lab), 1):
        sel = lab[sl] == i
        cnt = int(sel.sum())
        if cnt < STREAK_NMIN or cnt > STREAK_NMAX:
            continue
        ys, xs = np.nonzero(sel)
        xs, ys = xs + sl[1].start, ys + sl[0].start
        mx, my = xs.mean(), ys.mean()
        cxx, cyy, cxy = ((xs - mx) ** 2).mean(), ((ys - my) ** 2).mean(), ((xs - mx) * (ys - my)).mean()
        h = np.sqrt((cxx - cyy) ** 2 / 4 + cxy ** 2)
        l1, l2 = (cxx + cyy) / 2 + h, (cxx + cyy) / 2 - h
        if l2 <= 0:
            continue
        L, W = np.sqrt(12 * l1), np.sqrt(12 * l2)      # side lengths of the rectangle with these moments
        dk = int((b.thr3[ys, xs] - img[ys, xs]).sum())
        if (L / W < STREAK_ELONG or not STREAK_W[0] <= W <= STREAK_W[1] or L > STREAK_LMAX
                or not STREAK_FILL[0] <= cnt / (L * W) <= STREAK_FILL[1] or dk / cnt < STREAK_CONTRAST):
            continue
        out.append([mx, my, cnt, dk, 3])
    return out


def detect(img, b, spot=None, k=5):
    """img: 8-bit frame; b: Background; spot: (u, v) of the laser (aimcam: the spot centroid, or
    the brightest point when the spot is too big), or None."""
    img = np.asarray(img, np.int64)
    if b.version < 2:
        out = [x + [1] for x in _blobs(img, b.thr, None, NMIN, 0, 0)]
    else:
        v3 = b.version >= 3
        dm = V3_DARK_MAX if v3 else DARK_MAX
        out = [x + [1] for x in _blobs(img, b.thr, spot, V3_NMIN if v3 else NMIN, SPOT_NMIN, NMAX, b.black, dm)]
        for x in _blobs(img, b.thr2, spot, V3_CORE_NMIN if v3 else CORE_NMIN, CORE_SPOT_NMIN, NMAX, b.black, dm):
            if all((x[0] - a[0]) ** 2 + (x[1] - a[1]) ** 2 > MERGE_R ** 2 for a in out if a[4] == 1):
                out.append(x + [2])
        if not out:
            out = _streaks(img, b)
    out.sort(key=lambda x: -x[3])
    return [tuple(x) for x in out[:k]]


def spot_peak(img, min_contrast=40):
    """spot.h's candidate: top-left pixel of the brightest 2x2 sum; None if not bright enough."""
    img = np.asarray(img, np.int64)
    s = img[:-1, :-1] + img[1:, :-1] + img[:-1, 1:] + img[1:, 1:]
    y, x = np.unravel_index(np.argmax(s), s.shape)
    bgm = np.sort(img[4::8, 4::8].ravel())
    med = bgm[(len(bgm) - 1) // 2]
    if img[y:y + 2, x:x + 2].max() - med < min_contrast:
        return None
    return float(x), float(y)


def frame_spot(row, img):
    """The laser position aimcam uses for frame `row` of an index.txt (spot_u/v, or the peak)."""
    if row["sst"] == 0:
        return row["su"], row["sv"]
    return spot_peak(img) if row["sst"] == 2 else None


def load_index(d):
    """Rows of a recording's index.txt (aimcam -W) as dicts."""
    rows = []
    for line in open(os.path.join(d, "index.txt")):
        if line.startswith("#"):
            continue
        f = line.split()
        r = dict(file=f[0], px=int(f[1]), bg=f[2], seq=int(f[3]), ts=int(f[4]), ou=float(f[5]), ov=float(f[6]),
                 opx=int(f[7]), mode=int(f[8]), su=float(f[9]), sv=float(f[10]), sst=int(f[11]),
                 edge=int(f[14]), m=int(f[15]))
        kk = int(f[17]) if len(f) > 17 else 0
        r["blobs"] = [(float(f[18 + 3 * i]), float(f[19 + 3 * i]), int(f[20 + 3 * i])) for i in range(kk)]
        rows.append(r)
    return rows


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    # "P5 W H 255\n" + pixels
    parts = data.split(maxsplit=4)
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(data[-w * h:], np.uint8).reshape(h, w)


def check(d, replay_txt, version):
    """aimcam -P output (replay.sh) against this module, frame by frame. Returns (same, differ)."""
    rows = {r["file"]: r for r in load_index(d)}
    bgs, same, diff = {}, 0, 0
    for line in open(replay_txt):
        f = line.split()
        if len(f) < 13 or f[1] != "mode":
            continue
        file, su, sv, sst, k = f[0], float(f[8]), float(f[9]), int(f[10]), int(f[12])
        cb = [(float(f[13 + 3 * i]), float(f[14 + 3 * i]), int(f[15 + 3 * i])) for i in range(k)]
        r = rows[file]
        if r["bg"] not in bgs:
            bgs[r["bg"]] = Background(read_pgm(os.path.join(d, r["bg"])), version)
        img = read_pgm(os.path.join(d, file))
        sp = (su, sv) if sst == 0 else (spot_peak(img) if sst == 2 else None)
        pb = detect(img, bgs[r["bg"]], sp if version >= 2 else None)
        ok = len(pb) == len(cb) and all(abs(a[0] - b[0]) < 0.006 and abs(a[1] - b[1]) < 0.006 and a[2] == b[2]
                                        for a, b in zip(pb, cb))
        same += ok
        diff += not ok
        if not ok and diff <= 5:
            print(f"  {file}: aimcam {cb}  python {[(round(a[0], 2), round(a[1], 2), a[2]) for a in pb]}")
    return same, diff


if __name__ == "__main__":
    if sys.argv[1] == "check":
        s, df = check(sys.argv[2], sys.argv[3], int(sys.argv[4]))
        print(f"{s} frames identical, {df} different")
        sys.exit(1 if df else 0)
    d = sys.argv[1]
    rows = {r["seq"]: r for r in load_index(d)}
    seqs = [int(s) for s in sys.argv[2:]] or sorted(rows)[:20]
    bgs = {}
    for s in seqs:
        r = rows[s]
        if r["bg"] not in bgs:
            raw = read_pgm(os.path.join(d, r["bg"]))
            bgs[r["bg"]] = (Background(raw, 1), Background(raw, 2))
        img = read_pgm(os.path.join(d, r["file"]))
        sp = frame_spot(r, img)
        for v, b in zip((1, 2), bgs[r["bg"]]):
            print(f"{s} v{v}: " + "  ".join(f"{u:.2f},{vv:.2f} {n}px p{kind}" for u, vv, n, _, kind in detect(img, b, sp)))
