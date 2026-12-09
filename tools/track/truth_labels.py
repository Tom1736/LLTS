#!/usr/bin/env python3
"""Make LLM review the truth for a labelled set's noball frames, and write it into labels.csv.

  truth_labels.py <set dir>        e.g. recordings/detection-set-2026-12-01

The reference in labels.csv (detect_eval.py extract) calls a frame "noball" when the live detector's
track has no ball there. Many of those frames do show the ball: held in a hand, at an image edge,
or thrown. <set dir>/llm/ holds an image-by-image review of every noball frame:
  manifest.csv   review image -> frame file (images: frame | frame / background, v2 blobs numbered)
  haiku.csv      first pass, all noball frames: ball yes/no/unsure, where and how, scene, which
                 numbered box is the ball
  sonnet.csv     second pass on the frames the first pass called unsure (full resolution, pixel
                 ticks): ball yes/no, how, centre u,v, box, confidence
Truth per frame: the second pass where there is one, else the first. The 14 throws that were checked
by eye (docs/detection-dev.md) stay balls whatever the review says.

What changes in labels.csv (the original is kept once as labels_reference.csv and is always the input):
  truth                ball | no ball   (every row; ball for all frames that already had one)
  truth_src            reference | haiku | sonnet | eye
  truth_how, truth_conf, truth_notes   from the review
  ball_u, ball_v       for reviewed balls: the review's u,v, else the centre of the box it named,
                       else (eye-checked throws) the streak blob; ball_ref then says which (llm,
                       llm+v2box, eye+v2box). Balls without a position keep ball_u/v empty.
  categories           noball becomes ball_llm (with a position) or ball_llm_nopos (without)
  v1_hit, v2_hit       recomputed for reviewed balls with a position (blob within 30 px)
"""
import csv
import os
import shutil
import sys

TOL = 30
EXTRA = ["truth", "truth_src", "truth_how", "truth_conf", "truth_notes"]


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def blobs(s):
    return [tuple(float(x) for x in t.split(",")[:2]) for t in s.split()]


def hit(s, u, v):
    return int(any((bu - u) ** 2 + (bv - v) ** 2 <= TOL ** 2 for bu, bv in blobs(s)))


def main(d):
    ref = os.path.join(d, "labels_reference.csv")
    if not os.path.exists(ref):
        shutil.copy2(os.path.join(d, "labels.csv"), ref)
    rows = read(ref)
    man = {r["image"]: r["file"] for r in read(os.path.join(d, "llm", "manifest.csv"))}
    first = {man[r["image"]]: r for r in read(os.path.join(d, "llm", "haiku.csv"))}
    second = {man[r["image"]]: r for r in read(os.path.join(d, "llm", "sonnet.csv"))}

    stats = {}
    for r in rows:
        cats = r["categories"].split(";")
        for k in EXTRA:
            r[k] = ""
        if "noball" not in cats:
            r["truth"], r["truth_src"] = ("ball" if r["ball_u"] else "no ball"), "reference"
            continue
        v2 = blobs(r["v2_blobs"])
        if r["file"] in second:
            s = second[r["file"]]
            src, ball, how, conf, notes = "sonnet", s["ball"] == "yes", s["how"], s["confidence"], s["notes"]
            pos = (float(s["u"]), float(s["v"])) if s["u"] else None
            box = int(s["box"]) if s["box"] else None
        else:
            h = first[r["file"]]
            src, ball, how, conf, notes = "haiku", h["ball"] == "yes", "", "", h["notes"]
            how = h["ball_where"].split()[-1] if h["ball_where"] else ""
            pos = None
            box = next((int(t.split(":")[0]) for t in h["blob_labels"].split()
                        if t.split(":")[1] in ("ball", "ball_streak")), None)
        how_ref = "llm"
        if "streak" in cats and not ball:                    # eye-checked throw (detection-dev.md)
            src, ball, how, notes = "eye", True, "streak", f"eye-checked throw; review said: {notes}"
        if ball and pos is None and box and box <= len(v2):
            pos, how_ref = v2[box - 1], "llm+v2box"
        if src == "eye" and pos is None and v2:
            pos, how_ref = v2[0], "eye+v2box"
        r.update(truth="ball" if ball else "no ball", truth_src=src, truth_how=how if ball else "",
                 truth_conf=conf, truth_notes=notes)
        if ball:
            new = "ball_llm" if pos else "ball_llm_nopos"
            r["categories"] = ";".join(new if c == "noball" else c for c in cats)
            if pos:
                u, v = min(max(pos[0], 0), 639), min(max(pos[1], 0), 399)
                r["ball_u"], r["ball_v"], r["ball_ref"] = f"{u:.1f}", f"{v:.1f}", how_ref
                r["v1_hit"], r["v2_hit"] = hit(r["v1_blobs"], u, v), hit(r["v2_blobs"], u, v)
        key = (src, r["truth"], "pos" if ball and pos else "")
        stats[key] = stats.get(key, 0) + 1

    with open(os.path.join(d, "labels.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} rows to {os.path.join(d, 'labels.csv')} (input: labels_reference.csv)")
    for (src, t, p), n in sorted(stats.items()):
        print(f"  {src:7s} {t:8s} {'with position' if p else '':14s} {n}")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
