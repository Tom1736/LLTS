#!/usr/bin/env python3
"""Look at acam's snapshots (acam -O, follow3d_dual.py --snap): the raw rows of the frames it
searched, each with its frame line, and its background every 2 s. Runs on the PC (numpy, PIL).

  snap_view.py FILE.snap                       summary: frames, modes, time range, gaps
  snap_view.py FILE.snap --png DIR [select]    one PNG per frame, two panels:
      top     the frame as the detector sees it (raw rows scaled by the frame's brightness g around
              the black level; contrast stretched for display unless --no-stretch), the rest grey; band edges, search window (yellow),
              camera A's blobs (red circles, the size of their pixel count), acam's own target (green),
              and with --csv the tracker's prediction (cyan cross) and the blob it chose (white ring if
              used, magenta if gated out)
      bottom  darkness against the background, (p - black) / (bg - black): the detector calls a
              pixel dark below the ratio (-r, 50 %): red there, blue where brighter than the background,
              dark green where the background is too dark to judge (det3 leaves those out)
  select: --seq A B (seq range), --t A B (seconds after the first frame), --every N,
          --csv TRACKER.csv with --only track|gated|used|nomatch (the tracker's rows for camera A:
          track = in TRACK, gated = a blob but gated out, used = used, nomatch = in TRACK and no blob),
          --crop N (an N px square around the prediction / target instead of the whole picture)

File format: records back to back, each a 32-byte header ("ASN1", kind, w, y0, h as uint16, seq
uint32, ts int64 us, line_len, reserved as uint32), line_len bytes of frame line, w*h pixels;
kind 0 frame, kind 1 background (whole picture).
"""
import argparse
import collections
import csv
import math
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dual_core as dc  # noqa: E402

HDR = struct.Struct("<4sHHHHIqII")
W, H = 1280, 800


def read_snap(path):
    """-> list of records: dict(kind, seq, ts, y0, h, w, off (pixel offset in the file), line, fr)."""
    data = np.memmap(path, dtype=np.uint8, mode="r")
    recs, pos, n = [], 0, len(data)
    while pos + HDR.size <= n:
        magic, kind, w, y0, h, seq, ts, ll, _ = HDR.unpack_from(data, pos)
        if magic != b"ASN1":
            print(f"bad record at byte {pos}: stopping there", file=sys.stderr)
            break
        p = pos + HDR.size
        end = p + ll + w * h
        if end > n:
            print(f"last record cut short (file ended at {n} bytes)", file=sys.stderr)
            break
        line = bytes(data[p:p + ll]).decode(errors="replace").strip()
        r = dict(kind=kind, seq=seq, ts=ts, y0=y0, h=h, w=w, off=p + ll, line=line)
        r["fr"] = dc.parse_dual(line) if kind == 0 and line else None
        recs.append(r)
        pos = end
    return data, recs


def pixels(data, r):
    return np.asarray(data[r["off"]:r["off"] + r["w"] * r["h"]]).reshape(r["h"], r["w"])


def summary(recs):
    fr = [r for r in recs if r["kind"] == 0]
    bg = [r for r in recs if r["kind"] == 1]
    if not fr:
        print("no frames")
        return
    t0 = fr[0]["ts"]
    print(f"{len(fr)} frames, seq {fr[0]['seq']}..{fr[-1]['seq']}, {(fr[-1]['ts'] - t0) / 1e6:.1f} s; {len(bg)} backgrounds")
    kinds = collections.Counter()
    for r in fr:
        f = r["fr"] or {}
        kinds["SLOW" if r["h"] >= H else "FAST"] += 1
        kinds[f"cmode {f.get('cmode')}"] += 1
        kinds["settling (flag 2)"] += f.get("unc") == 2
        kinds["with blobs"] += bool(f.get("cands"))
    for k, v in sorted(kinds.items()):
        print(f"  {k:20s} {v}")
    # time line: frames per second saved and the share with blobs
    per = collections.defaultdict(lambda: [0, 0, 0])
    for r in fr:
        s = int((r["ts"] - t0) / 1e6)
        per[s][0] += 1
        per[s][1] += bool((r["fr"] or {}).get("cands"))
        per[s][2] += r["h"] < H
    print("  s  saved  blobs  fast")
    for s in sorted(per):
        print(f"{s:3d} {per[s][0]:6d} {per[s][1]:6d} {per[s][2]:5d}")


def load_csv(path):
    """The tracker's camera A rows by seq."""
    out = {}
    for x in csv.DictReader(open(path)):
        if x["cam"] == "A":
            out[int(x["seq"])] = x
    return out


def render(data, r, bg, row, black, ratio, crop, stretch=True):
    from PIL import Image, ImageDraw
    f = r["fr"] or {}
    g = f.get("gain") or 1.0
    y0, h = r["y0"], r["h"]
    raw = pixels(data, r).astype(np.float32)
    sc = np.clip(black + (raw - black) / max(g, 0.02), 0, 255)          # as the detector sees it
    top = np.full((H, W), 60, np.uint8)
    lo, hi = np.percentile(sc[::4, ::8], [1, 99.5]) if stretch else (0, 255)   # display only
    top[y0:y0 + h] = np.clip((sc - lo) * 255 / max(hi - lo, 1), 0, 255).astype(np.uint8)
    bot = np.full((H, W, 3), 40, np.uint8)
    if bg is not None:
        b = pixels(data, bg)[y0:y0 + h].astype(np.float32)
        dark = (sc - black) / np.maximum(b - black, 1)
        rgb = np.zeros((h, W, 3), np.uint8)
        k = np.clip(dark, 0, 2)
        grey = (np.clip(k, 0, 1) * 200).astype(np.uint8)
        rgb[..., 0] = rgb[..., 1] = rgb[..., 2] = grey
        m = dark < ratio / 100.0
        rgb[m] = (255, 40, 40)
        hi = dark > 1.5
        rgb[hi] = (60, 120, 255)
        rgb[b - black < 8] = (0, 70, 0)                               # too dark to judge: det3 leaves it out
        bot[y0:y0 + h] = rgb
    img = Image.fromarray(np.vstack([np.stack([top] * 3, -1), bot]))
    d = ImageDraw.Draw(img)
    for off in (0, H):
        d.rectangle([0, y0 + off, W - 1, y0 + h - 1 + off], outline=(90, 90, 90))
        if f.get("wx1", 0) > f.get("wx0", 0) and f.get("wy1", 0) > f.get("wy0", 0):
            d.rectangle([f["wx0"], f["wy0"] + off, f["wx1"], f["wy1"] + off], outline=(255, 220, 0))
        for (u, v, px) in f.get("cands", []):
            rr = max(3.0, math.sqrt(px / math.pi))
            d.ellipse([u - rr, v - rr + off, u + rr, v + rr + off], outline=(255, 60, 60), width=2)
        if f.get("trk"):
            tu, tv, tr = f["tu"], f["tv"], max(f["tr"], 4)
            d.rectangle([tu - tr, tv - tr + off, tu + tr, tv + tr + off], outline=(60, 255, 60))
        if row is not None and row["pred_u"] not in ("nan", ""):
            pu, pv = float(row["pred_u"]), float(row["pred_v"])
            d.line([pu - 12, pv + off, pu + 12, pv + off], fill=(0, 255, 255), width=2)
            d.line([pu, pv - 12 + off, pu, pv + 12 + off], fill=(0, 255, 255), width=2)
            if row["u"] not in ("nan", ""):
                u, v = float(row["u"]), float(row["v"])
                col = (255, 255, 255) if row["used"] == "1" else (255, 0, 255)
                d.ellipse([u - 6, v - 6 + off, u + 6, v + 6 + off], outline=col, width=2)
    txt = (f"seq {r['seq']}  {'SLOW' if h >= H else 'FAST'} rows {y0}+{h}  cmode {f.get('cmode')}  flag {f.get('unc')}  "
           f"g {g:.3f}  expo {f.get('expo', 0):.0f} us  blobs {len(f.get('cands', []))}  miss {f.get('miss')}")
    if row is not None:
        txt += f"   tracker: {row['mode']} n {row['n']} used {row['used']} nis {row['nis']}  Z {row['Z']} mm"
    if crop:
        if row is not None and row["pred_u"] not in ("nan", ""):
            cu, cv = float(row["pred_u"]), float(row["pred_v"])
        elif f.get("trk"):
            cu, cv = f["tu"], f["tv"]
        else:
            cu, cv = W / 2, y0 + h / 2
        x0 = int(min(max(cu - crop / 2, 0), W - crop))
        yc = int(min(max(cv - crop / 2, 0), H - crop))
        a = img.crop((x0, yc, x0 + crop, yc + crop))
        b = img.crop((x0, yc + H, x0 + crop, yc + crop + H))
        out = Image.new("RGB", (2 * crop, crop + 16))
        out.paste(a, (0, 16))
        out.paste(b, (crop, 16))
        ImageDraw.Draw(out).text((4, 2), txt, fill=(255, 255, 255))
        return out
    d.rectangle([0, 0, W, 16], fill=(0, 0, 0))
    d.text((4, 2), txt, fill=(255, 255, 255))
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("snap")
    ap.add_argument("--png", help="write PNGs to this directory")
    ap.add_argument("--seq", nargs=2, type=int)
    ap.add_argument("--t", nargs=2, type=float, help="seconds after the first frame")
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--csv", help="the tracker's log of the same run (follow3d_dual_*.csv)")
    ap.add_argument("--only", choices=["track", "gated", "used", "nomatch"])
    ap.add_argument("--crop", type=int, default=0, help="N px square around the prediction (two panels side by side)")
    ap.add_argument("--black", type=int, default=16, help="acam -b")
    ap.add_argument("--ratio", type=int, default=50, help="acam -r, percent")
    ap.add_argument("--max", type=int, default=2000, help="at most this many PNGs")
    ap.add_argument("--no-stretch", action="store_true", help="top panel as the detector's levels (default: contrast stretched)")
    a = ap.parse_args()

    data, recs = read_snap(a.snap)
    if not a.png:
        summary(recs)
        return
    rows = load_csv(a.csv) if a.csv else {}
    if a.only and not rows:
        ap.error("--only needs --csv")
    os.makedirs(a.png, exist_ok=True)
    frames = [r for r in recs if r["kind"] == 0]
    t0 = frames[0]["ts"] if frames else 0
    bg, nout, k = None, 0, 0
    for r in recs:
        if r["kind"] == 1:
            bg = r
            continue
        if a.seq and not a.seq[0] <= r["seq"] <= a.seq[1]:
            continue
        if a.t and not a.t[0] <= (r["ts"] - t0) / 1e6 <= a.t[1]:
            continue
        row = rows.get(r["seq"])
        if a.only:
            if row is None or row["mode"] != "track":
                continue
            if a.only == "gated" and not (row["used"] == "0" and int(row["n"]) > 0):
                continue
            if a.only == "used" and row["used"] != "1":
                continue
            if a.only == "nomatch" and int(row["n"]) > 0:
                continue
        k += 1
        if (k - 1) % a.every:
            continue
        im = render(data, r, bg, row, a.black, a.ratio, a.crop, not a.no_stretch)
        im.save(os.path.join(a.png, f"{(r['ts'] - t0) / 1e6:08.3f}_{r['seq']}.png"))
        nout += 1
        if nout >= a.max:
            print(f"stopped at --max {a.max}", file=sys.stderr)
            break
    print(f"{nout} PNGs in {a.png}" + ("" if bg is not None else " (no background record before them: no darkness panel)"))


if __name__ == "__main__":
    main()
