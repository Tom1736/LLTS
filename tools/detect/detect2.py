"""Detector prototype v3 (docs/detection-plan.md, steps 2-5), run on aimcam_crop -R recordings.

Per band frame, with e = background x the frame's flicker gain (as aimcam_crop):
  1. noise: sigma(e) = sqrt(C0 + C1 e) grey levels (shot noise; measured on the empty scene of
     2026-12-02, the same in both cameras), so "dark" means "darker than the noise allows", not
     "below 50 %": a dim wall no longer switches the detector off.
  2. seeds: z = (e - p) / sigma >= z_seed, e - p >= d_seed grey levels and p <= r_seed e
     (a shadow rarely gets below ~0.55 of the wall, the object does).
  3. growth (hysteresis): from the seeds over pixels with z >= z_grow and p <= r_grow e, and over
     laser glare (p >= e + max(5 sigma, glare_d)): the laser spot on the object is part of the
     object, so a dark ring around the glare is found as one disc with its true centre. Glare
     with no dark seed (the spot on the wall) never becomes a blob.
  4. opening (radius open_r): cuts the cable and other thin lines off the object, so it no longer
     touches the band edge through its cable.
  5. a blob: n pixels in [n_min, n_max], at least dark_frac of them dark, n_seed seeds,
     elongation <= elong_max; score = sum of min(z, 15) over its dark pixels.

usage: detect2.py RUN_DIR [--empty RUN1_DIR] [--crops DIR] [param=value ...]
  RUN_DIR with labels.npz (label.py); --empty: a recording without the object, for false blobs.
"""
import argparse
import glob
import os
import sys
import time

import numpy as np
from scipy import ndimage

import bands
import detect_eval as de

W, H = 640, 400


class P:
    c0, c1 = 1.0, 0.15
    levels = (0.5, 0.38, 0.27)        # ratio thresholds, loosest first
    z_min, z_seed, d_seed = 4.0, 6.0, 8.0
    glare_d = 25.0
    close_r, open_r = 1, 2
    n_min, n_max = 120, 6000
    n_seed = 20
    dark_frac = 0.3
    elong_max = 2.5
    fill_min = 0.55                   # pixels / area of the moments' ellipse
    merge_px = 6.0
    glare_in = 10                     # glare pixels inside a blob's spans that make it "the object with the laser on it"
    step_min = 0.3                    # hard edge: wall 2-4 px outside minus the blob's dark pixels, in ratio


def _disk(r):
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    return (xx * xx + yy * yy) <= r * r + r


def _step(lab, k, ys, xs, ratio, dk):
    """Median ratio in a ring 2..4 px outside the blob minus the median ratio of its dark pixels."""
    y0, y1, x0, x1 = max(ys.min() - 5, 0), ys.max() + 6, max(xs.min() - 5, 0), xs.max() + 6
    sub = lab[y0:y1, x0:x1] == k
    ring = ndimage.binary_dilation(sub, _disk(4)) & ~ndimage.binary_dilation(sub, _disk(1))
    r = ratio[y0:y1, x0:x1][ring]
    if r.size < 10:
        return 0.0
    return float(np.median(r) - np.median(ratio[ys[dk], xs[dk]]))


def _spans(sub):
    """Fill each row between its first and last pixel, and each column likewise (union)."""
    out = np.zeros_like(sub)
    for a, axis in ((sub, 1), (sub.T, 0)):
        any_ = a.any(1)
        lo = np.argmax(a, 1)
        hi = a.shape[1] - 1 - np.argmax(a[:, ::-1], 1)
        idx = np.arange(a.shape[1])[None, :]
        f = any_[:, None] & (idx >= lo[:, None]) & (idx <= hi[:, None])
        out |= f if axis == 1 else f.T
    return out


def _sharp(win_mask, grad_win):
    """Median gradient (of the ratio image) over the blob's border pixels."""
    border = win_mask & ~ndimage.binary_erosion(win_mask)
    g = grad_win[border]
    return float(np.median(g)) if g.size else 0.0


def _blobs(m, dark, seed, z, ratio, y0, h, frame_h, p, level, glare=None, grad=None):
    lab, n = ndimage.label(m)
    if n == 0:
        return []
    idx = np.arange(1, n + 1)
    nseed = ndimage.sum(seed, lab, idx)
    out = []
    for k in np.nonzero(nseed >= p.n_seed)[0] + 1:
        ys, xs = np.nonzero(lab == k)
        # holes enclosed by the blob are the object too (the laser glare and its blooming fringe);
        # with laser glare inside, also gaps in the dark ring: row and column spans
        by0, bx0 = ys.min(), xs.min()
        win = lab[by0:ys.max() + 1, bx0:xs.max() + 1]
        sub = ndimage.binary_fill_holes(win == k)
        if glare is not None:
            sp = _spans(win == k)
            if (glare[by0:ys.max() + 1, bx0:xs.max() + 1] & sp).sum() >= p.glare_in:
                sub |= sp
        hy, hx = np.nonzero(sub & (win == 0))
        if len(hy):
            lab[hy + by0, hx + bx0] = k
            ys, xs = np.nonzero(lab == k)
        npx = len(ys)
        if npx < p.n_min or npx > p.n_max:
            continue
        dk = dark[ys, xs]
        if dk.mean() < p.dark_frac:
            continue
        mx, my = xs.mean(), ys.mean()
        cxx, cyy, cxy = ((xs - mx) ** 2).mean(), ((ys - my) ** 2).mean(), ((xs - mx) * (ys - my)).mean()
        hh = np.sqrt((cxx - cyy) ** 2 / 4 + cxy * cxy)
        l1, l2 = (cxx + cyy) / 2 + hh, (cxx + cyy) / 2 - hh
        if l2 <= 0:
            continue
        elong = np.sqrt(l1 / l2)
        fill = npx / (4 * np.pi * np.sqrt(l1 * l2))
        cut = (ys.min() == 0 and y0 > 0) or (ys.max() == h - 1 and y0 + h < frame_h)
        ok = elong <= p.elong_max and fill >= p.fill_min
        step = _step(lab, k, ys, xs, ratio, dk) if ok else 0.0
        sharp = 0.0
        if ok and grad is not None:
            wy0, wy1, wx0, wx1 = max(ys.min() - 1, 0), ys.max() + 2, max(xs.min() - 1, 0), xs.max() + 2
            sharp = _sharp(lab[wy0:wy1, wx0:wx1] == k, grad[wy0:wy1, wx0:wx1])
        out.append(dict(u=float(mx), v=float(my + y0), n=npx, ndark=int(dk.sum()), level=level,
                        score=float(np.minimum(z[ys, xs][dk], 15).sum()), cut=bool(cut), elong=float(elong),
                        fill=float(fill), step=step, sharp=sharp, ok=ok and step >= p.step_min))
    return out


def detect(img, y0, bg_rows, gain, p=P, frame_h=H):
    """Blobs in one band: list of dicts (u, v in the frame, n, ndark, score, cut, elong, fill, level)."""
    e = bg_rows * gain
    x = img.astype(np.float32)
    d = e - x
    sig = np.sqrt(p.c0 + p.c1 * np.maximum(e, 0))
    z = d / sig
    seed = (z >= p.z_seed) & (d >= p.d_seed)
    if not (seed & (x <= p.levels[0] * e)).any():
        return []
    glare = x >= e + np.maximum(5 * sig, p.glare_d)
    h = img.shape[0]
    ratio = x / np.maximum(e, 1.0)
    # edge strength: Sobel of the ratio image, light smoothing first (noise on a dim wall)
    rs = ndimage.uniform_filter(np.minimum(ratio, 1.5), 3)
    grad = np.hypot(ndimage.sobel(rs, 0), ndimage.sobel(rs, 1)) / 8
    cands = []
    for lv in p.levels:
        dark = (z >= p.z_min) & (x <= lv * e)
        m = dark | glare
        if p.close_r:
            m = ndimage.binary_closing(m, structure=_disk(p.close_r))
        if p.open_r:      # opening; the band's edge counts as set, so blobs at the edge keep their edge rows
            m = ndimage.binary_dilation(ndimage.binary_erosion(m, _disk(p.open_r), border_value=1), _disk(p.open_r))
        cands += [b for b in _blobs(m, dark, seed & dark, z, ratio, y0, h, frame_h, p, lv, glare, grad) if b["ok"]]
    # one object found at several levels: keep the blob whose outline is sharpest (the object's own
    # edge, not the soft edge of a shadow merged with it)
    found = []
    for b in sorted(cands, key=lambda b: -b["sharp"]):
        if any(np.hypot(b["u"] - f["u"], b["v"] - f["v"]) < max(p.merge_px, 0.8 * np.sqrt(max(f["n"], b["n"]) / np.pi))
               for f in found):
            continue
        found.append(b)
    found.sort(key=lambda b: -b["score"])
    return found


def run_labelled(run, cam, labels, p=P, crops=None):
    bs = bands.read_bands(sorted(glob.glob(os.path.join(run, f"bands_*_{cam}")))[-1])
    bg, _, _ = de.background(bs)
    rows = np.load(os.path.join(run, f"eval_{cam}.npy"), allow_pickle=True)
    res = []
    t0 = time.perf_counter()
    for r in rows:
        b = bs[r["i"]]
        bl = detect(b.img, b.y0, bg[b.y0:b.y0 + b.h], r["gain"], p)
        gate = max(r["r"], 5.0)
        near = [x for x in bl if not x["cut"] and np.hypot(x["u"] - r["u"], x["v"] - r["v"]) <= gate]
        far = [x for x in bl if not x["cut"] and np.hypot(x["u"] - r["u"], x["v"] - r["v"]) > 2.5 * r["r"]]
        err = min((np.hypot(x["u"] - r["u"], x["v"] - r["v"]) for x in near), default=np.nan)
        best_is_ball = bool(bl) and not bl[0]["cut"] and np.hypot(bl[0]["u"] - r["u"], bl[0]["v"] - r["v"]) <= gate
        res.append(dict(r, found3=bool(near), err3=err, far3=len(far), top3=best_is_ball))
    dt = (time.perf_counter() - t0) / max(len(rows), 1)
    if crops:
        _crops(bs, res, cam, crops)
    return res, dt


def run_empty(run, cam, p=P):
    bs = bands.read_bands(sorted(glob.glob(os.path.join(run, f"bands_*_{cam}")))[0])
    bg, _, _ = de.background(bs)
    S = [b for b in bs if not b.flags & bands.F_LEARN]
    nb, frames_with = 0, 0
    ex = []
    for b in S:
        rows = bg[b.y0:b.y0 + b.h]
        bl = [x for x in detect(b.img, b.y0, rows, de.flicker_gain(b.img, rows), p) if not x["cut"]]
        nb += len(bl)
        frames_with += bool(bl)
        if bl and len(ex) < 12:
            ex.append((b, bl))
    return len(S), nb, frames_with, ex


def _crops(bs, res, cam, out):
    from PIL import Image, ImageDraw
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(2)
    sel = [r for r in res if not r["found3"]]
    if not sel:
        return
    pick = [sel[j] for j in sorted(rng.choice(len(sel), min(30, len(sel)), replace=False))]
    tiles = []
    for r in pick:
        b = bs[r["i"]]
        full = np.zeros((H, W), np.float32)
        full[b.y0:b.y0 + b.h] = b.img
        k = 48
        x0, y0 = int(r["u"]) - k, int(r["v"]) - k
        c = np.zeros((2 * k, 2 * k), np.float32)
        gy0, gx0, gy1, gx1 = max(y0, b.y0), max(x0, 0), min(y0 + 2 * k, b.y0 + b.h), min(x0 + 2 * k, W)
        c[gy0 - y0:gy1 - y0, gx0 - x0:gx1 - x0] = full[gy0:gy1, gx0:gx1]
        im = Image.fromarray(np.clip(c * 3, 0, 255).astype(np.uint8)).resize((192, 192), Image.NEAREST).convert("RGB")
        dr = ImageDraw.Draw(im)
        R = r["r"] * 2
        dr.ellipse((96 - R, 96 - R, 96 + R, 96 + R), outline=(255, 60, 60))
        dr.text((3, 2), f"bg {r['bg']:.0f} ball {r['ball']:.0f}", fill=(255, 255, 0))
        dr.text((3, 178), f"{r['seq']} r{r['r']:.0f}{' L' if r['laser'] else ''}", fill=(255, 255, 0))
        tiles.append(im)
    mos = Image.new("RGB", (6 * 194, ((len(tiles) + 5) // 6) * 194))
    for j, t in enumerate(tiles):
        mos.paste(t, ((j % 6) * 194, (j // 6) * 194))
    mos.save(os.path.join(out, f"{cam}_missed_v3.png"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run")
    ap.add_argument("--empty", default=None)
    ap.add_argument("--crops", default=None)
    ap.add_argument("params", nargs="*", help="name=value overrides of class P")
    a = ap.parse_args()
    for kv in a.params:
        k, v = kv.split("=")
        cur = getattr(P, k)
        setattr(P, k, tuple(float(t) for t in v.split(",")) if isinstance(cur, tuple) else type(cur)(float(v)))
    labels = np.load(os.path.join(a.run, "labels.npz"))
    for cam in "AB":
        res, dt = run_labelled(a.run, cam, labels, P, a.crops)
        f_old = np.array([r["found"] for r in res])
        f_new = np.array([r["found3"] for r in res])
        top = np.array([r["top3"] for r in res])
        err = np.array([r["err3"] for r in res])
        far = np.array([r["far3"] for r in res])
        print(f"camera {cam}: {len(res)} labelled frames: found now {f_old.mean():.1%} -> v3 {f_new.mean():.1%} "
              f"(best-scoring blob is the object {top.mean():.1%}); centre vs label median {np.nanmedian(err):.2f} px, "
              f"p90 {np.nanpercentile(err, 90):.2f}; other blobs per frame {far.mean():.3f}; {dt * 1e3:.1f} ms/frame (numpy)")
        for key, edges in (("bg", [0, 25, 40, 60, np.inf]), ("ratio", [0, 0.5, 0.8, np.inf])):
            v = np.array([r[key] for r in res])
            s = []
            for lo, hi in zip(edges[:-1], edges[1:]):
                m = (v >= lo) & (v < hi)
                if m.sum():
                    s.append(f"{lo:g}-{hi:g}: {f_old[m].mean():.0%} -> {f_new[m].mean():.0%} ({m.sum()})")
            print(f"   by {key}: " + "; ".join(s))
        if a.empty:
            n, nb, fw, _ = run_empty(a.empty, cam, P)
            print(f"   empty scene: {n} frames, {nb} blobs ({nb / n:.4f} per frame), {fw} frames with a blob")


if __name__ == "__main__":
    sys.exit(main())
