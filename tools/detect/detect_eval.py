"""How the current detector (aimcam_crop's frame lines) does on labelled band recordings, and what the
ball looks like where it is missed (docs/detection-plan.md, step 0).

For every recorded frame with the ball wholly inside the band (labels from label.py):
  found     a blob of that frame's line (the k darkest uncut blobs, or the followed one) within
            max(r, 5) px of the label
  bg        background brightness under the ball (grey levels; the last background learned)
  ratio     ball / background inside 0.7 r (the frame scaled by its flicker gain, as aimcam_crop does)
  diff      background - ball inside 0.7 r, grey levels
  laser     the laser spot (from the frame line) within 1.2 r of the label
Prints recall by background brightness, ratio, laser, flicker phase and image region, and writes
crops of missed and found frames (--crops DIR).

usage: detect_eval.py RUN_DIR [--crops DIR] [--n-crops 30]
"""
import argparse
import glob
import os
import sys

import numpy as np

import bands

W, H = 640, 400


def background(bs):
    """Mean background of the last learning sweep (aimcam_crop's bg_img, before rounding), per-pixel
    temporal sd over its frames (flicker included), and the frames' indices."""
    idx = [i for i, b in enumerate(bs) if b.flags & bands.F_LEARN]
    if not idx:
        raise ValueError("no learning frames recorded")
    sess, cur = [], [idx[0]]
    for i in idx[1:]:
        if bs[i].seq - bs[cur[-1]].seq > 50:
            sess.append(cur)
            cur = []
        cur.append(i)
    sess.append(cur)
    last = sess[-1]
    acc = np.zeros((4, H, W))
    acc2 = np.zeros((4, H, W))
    cnt = np.zeros((4, H))
    for i in last:
        b = bs[i]
        x = b.img.astype(float)
        ph = b.seq % 4
        acc[ph, b.y0:b.y0 + b.h] += x
        acc2[ph, b.y0:b.y0 + b.h] += x * x
        cnt[ph, b.y0:b.y0 + b.h] += 1
    c = np.maximum(cnt, 1)[:, :, None]
    m = acc / c
    sd = np.sqrt(np.maximum(acc2 / c - m * m, 0)).mean(0)
    return m.mean(0), sd, last


def flicker_gain(img, bg_rows):
    """aimcam_crop's flicker_gain: median of img / bg on a sparse grid where 24 <= bg < 200."""
    g = bg_rows[2::4, 4::8]
    p = img[2::4, 4::8].astype(float)
    ok = (g >= 24) & (g < 200)
    if ok.sum() < 50:
        return 1.0
    r = float(np.median(p[ok] / g[ok]))
    return r if r > 0.3 else 1.0


def frame_lines(run, cam):
    """{seq: parsed line} for camera cam: A from its own log (every frame), B from the pairs' lines file."""
    out = {}
    if cam == "A":
        return bands.read_frame_lines(os.path.join(run, "aimcam3d_crop.log"))
    path = sorted(glob.glob(os.path.join(run, "follow3d_crop_*_lines.txt")))[-1]
    with open(path) as f:
        for line in f:
            d = bands.parse_frame_line(line.split("\t")[0])
            if d:
                out[d["seq"]] = d
    return out


def disc(r, scale):
    k = int(np.ceil(r * scale))
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    return yy, xx, (yy * yy + xx * xx) <= (r * scale) ** 2


def evaluate(run, cam, labels, crops=None, n_crops=30):
    d = sorted(glob.glob(os.path.join(run, f"bands_*_{cam}")))[-1]
    bs = bands.read_bands(d)
    bg, sd, _ = background(bs)
    lines = frame_lines(run, cam)
    lab, meta = labels[cam + "_lab"], labels[cam + "_meta"]
    rows = []
    for i, b in enumerate(bs):
        u, v, r = lab[i]
        if not np.isfinite(u) or b.flags & bands.F_LEARN:
            continue
        if v - r < b.y0 or v + r >= b.y0 + b.h or u - r < 0 or u + r >= W:
            continue
        ln = lines.get(b.seq)
        if ln is None:
            continue
        g = flicker_gain(b.img, bg[b.y0:b.y0 + b.h])
        yy, xx, m = disc(r, 0.7)
        ys, xs = np.clip(np.round(v + yy[m]).astype(int), b.y0, b.y0 + b.h - 1), np.clip(np.round(u + xx[m]).astype(int), 0, W - 1)
        pin = b.img[ys - b.y0, xs].astype(float)
        bin_ = bg[ys, xs] * g
        gate = max(r, 5.0)
        found = any(np.hypot(bu - u, bv - v) <= gate for bu, bv, _ in ln["blobs"]) or \
            (ln["ou"] >= 0 and np.hypot(ln["ou"] - u, ln["ov"] - v) <= gate)
        laser = ln["su"] >= 0 and np.hypot(ln["su"] - u, ln["sv"] - v) <= 1.2 * r
        rows.append(dict(i=i, seq=b.seq, u=u, v=v, r=r, found=found, bg=float(np.median(bg[ys, xs])),
                         ratio=float(np.median(pin) / max(np.median(bin_), 1e-3)), diff=float(np.median(bin_ - pin)),
                         ball=float(np.median(pin)), sd=float(np.median(sd[ys, xs])), laser=laser, ph=b.seq % 4,
                         nblobs=len(ln["blobs"]), trk=ln["trk"], gain=g))
    if crops and rows:
        os.makedirs(crops, exist_ok=True)
        _crops(bs, bg, rows, cam, crops, n_crops)
    return rows, bg, sd


def _crops(bs, bg, rows, cam, out, n):
    from PIL import Image, ImageDraw
    rng = np.random.default_rng(1)
    for kind, sel in (("missed", [r for r in rows if not r["found"]]), ("found", [r for r in rows if r["found"]])):
        if not sel:
            continue
        pick = [sel[j] for j in sorted(rng.choice(len(sel), min(n, len(sel)), replace=False))]
        tiles = []
        for r in pick:
            b = bs[r["i"]]
            full = np.zeros((H, W), np.float32)
            full[b.y0:b.y0 + b.h] = b.img
            k = 48
            x0, y0 = int(r["u"]) - k, int(r["v"]) - k
            c = np.zeros((2 * k, 2 * k), np.float32)
            gy0, gx0 = max(y0, b.y0), max(x0, 0)
            gy1, gx1 = min(y0 + 2 * k, b.y0 + b.h), min(x0 + 2 * k, W)
            c[gy0 - y0:gy1 - y0, gx0 - x0:gx1 - x0] = full[gy0:gy1, gx0:gx1]
            im = Image.fromarray(np.clip(c * 3, 0, 255).astype(np.uint8)).resize((192, 192), Image.NEAREST).convert("RGB")
            dr = ImageDraw.Draw(im)
            R = r["r"] * 2
            dr.ellipse((96 - R, 96 - R, 96 + R, 96 + R), outline=(255, 60, 60))
            dr.text((3, 2), f"bg {r['bg']:.0f} ball {r['ball']:.0f}", fill=(255, 255, 0))
            dr.text((3, 178), f"{r['seq']} r{r['r']:.0f}{' L' if r['laser'] else ''}", fill=(255, 255, 0))
            tiles.append(im)
        cols = 6
        mos = Image.new("RGB", (cols * 194, ((len(tiles) + cols - 1) // cols) * 194))
        for j, t in enumerate(tiles):
            mos.paste(t, ((j % cols) * 194, (j // cols) * 194))
        mos.save(os.path.join(out, f"{cam}_{kind}.png"))


def table(rows, key, edges, fmt="{:.0f}"):
    out = []
    v = np.array([r[key] for r in rows])
    f = np.array([r["found"] for r in rows])
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (v >= lo) & (v < hi)
        if m.sum():
            out.append(f"{fmt.format(lo)}-{fmt.format(hi) if np.isfinite(hi) else ''}: {f[m].mean():4.0%} of {m.sum()}")
    return "; ".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run")
    ap.add_argument("--crops", default=None)
    ap.add_argument("--n-crops", type=int, default=30)
    a = ap.parse_args()
    labels = np.load(os.path.join(a.run, "labels.npz"))
    for cam in "AB":
        if cam + "_lab" not in labels:
            continue
        rows, bg, sd = evaluate(a.run, cam, labels, a.crops, a.n_crops)
        if not rows:
            print(f"camera {cam}: no labelled frames")
            continue
        f = np.array([r["found"] for r in rows])
        print(f"\ncamera {cam}: ball wholly in the band in {len(rows)} recorded frames, found in {f.mean():.1%}")
        print(f"  background median {np.median(bg):.0f} grey, temporal sd median {np.median(sd):.1f}")
        for kind, sel in (("found", f), ("missed", ~f)):
            if sel.sum():
                R = [r for r, s in zip(rows, sel) if s]
                q = lambda k: np.median([r[k] for r in R])   # noqa: E731
                print(f"  {kind:6s}: bg {q('bg'):.0f}, ball {q('ball'):.0f}, ratio {q('ratio'):.2f}, diff {q('diff'):.0f} grey, "
                      f"sd {q('sd'):.1f}, r {q('r'):.1f} px, laser on it {np.mean([r['laser'] for r in R]):.0%}")
        print("  by background:", table(rows, "bg", [0, 15, 25, 40, 60, 90, np.inf]))
        print("  by ratio:     ", table(rows, "ratio", [0, 0.3, 0.4, 0.5, 0.6, 0.8, np.inf], "{:.1f}"))
        print("  by diff:      ", table(rows, "diff", [-np.inf, 5, 10, 15, 20, 30, np.inf]))
        print("  laser on ball:", table(rows, "laser", [0, 0.5, 1.5], "{:.0f}"))
        print("  flicker phase:", table(rows, "ph", [0, 1, 2, 3, 4]))
        print("  by u:         ", table(rows, "u", [0, 160, 320, 480, 640]))
        print("  by v:         ", table(rows, "v", [0, 100, 200, 300, 400]))
        print("  by radius:    ", table(rows, "r", [0, 8, 11, 14, 18, np.inf]))
        np.save(os.path.join(a.run, f"eval_{cam}.npy"), rows, allow_pickle=True)


if __name__ == "__main__":
    sys.exit(main())
