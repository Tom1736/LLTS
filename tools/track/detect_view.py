#!/usr/bin/env python3
"""Browse detection data frame by frame: labelled sets and raw recordings.

  detect_view.py [dir]     default: the newest set under recordings/; all of them are in the Set list

Two kinds of data, found under recordings/:
  labelled set     a folder with labels.csv (detect_eval.py extract, e.g. detection-set-2026-12-01):
                   frames, their backgrounds, the reference ball, and the blobs v1 and v2 reported.
                   Where labels.csv has a `truth` column (truth labels from LLM review, see
                   truth_labels.py), it is shown and can be filtered on.
  raw recording    a folder with camera folders holding <W>_<time>.raw (+ .txt, .pts), as written by
                   tools/record_ball.sh (e.g. ball_20261202; unpack the .raw.zst with zstd -d first).
                   No labels; the background is the median of the first BG_S seconds, which the
                   recording starts with an empty scene for.

Overlays: reference ball (green, circle = the 30 px hit tolerance), laser (red cross), v1 (orange) and
v2 (cyan) blobs as recorded, labelled with pass (1 normal, 2 core, 3 streak) and size; "live" runs
detect_ref.py as it is now (magenta), with the version chosen under Detector (v3 = aimcam_crop's).

Views (m): frame | background | frame / background (grey 128 = like the wall, darker = darker)
| thresholds of the chosen detector version (red: below pass 1, yellow: below the core pass,
blue: wall too dark or masked, no rule applies there).

Keys: Left/Right previous/next, PgUp/PgDn 10 back/forward, Home/End, Space play/pause,
m view, c contrast stretch, z zoom, r rotate 180 (the cameras are mounted upside down),
1 reference, 2 laser, 3 v1, 4 v2, 5 live, s save PNG (to <set>/views/).
The pixel under the mouse is shown with its background and thresholds.
Needs numpy, scipy, Pillow and tkinter.
"""
import csv
import glob
import os
import sys
import tkinter as tk
from tkinter import ttk

import numpy as np
from PIL import Image, ImageDraw, ImageTk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import detect_ref as D  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
REC = os.path.join(ROOT, "recordings")
TOL = 30
BG_S = 1.5
VIEWS = ["frame", "background", "frame / background", "thresholds"]
COL = dict(ref=(60, 230, 60), laser=(255, 40, 40), v1=(255, 150, 0), v2=(0, 220, 255), live=(255, 0, 255))
MISS_FILTERS = ["v1 miss", "v2 miss", "v1 miss, v2 hit", "v2 miss, v1 hit"]


def parse_blobs(s):
    out = []
    for tok in s.split():
        u, v, n, p = tok.split(",")
        out.append((float(u), float(v), int(n), int(p[1:])))
    return out


def fnum(s):
    return float(s) if s not in ("", None) else None


class LabelledSet:
    """A folder with labels.csv, one sub-folder per source recording, frames and backgrounds as PGM."""
    kind, version, flip = "labelled", 2, False

    def __init__(self, d):
        self.d = d
        with open(os.path.join(d, "labels.csv"), newline="") as f:
            self.rows = list(csv.DictReader(f))
        for r in self.rows:
            r["seq"] = int(r["seq"])
            r["cats"] = [c for c in r["categories"].split(";") if c]
            r["ball"] = (fnum(r["ball_u"]), fnum(r["ball_v"])) if r["ball_u"] else None
            r["laser"] = (fnum(r["laser_u"]), fnum(r["laser_v"])) if r["laser_u"] else None
            r["v1"], r["v2"] = parse_blobs(r["v1_blobs"]), parse_blobs(r["v2_blobs"])
            r["src"] = r["file"].split("/")[0]
        self.sources = sorted({r["src"] for r in self.rows})
        self.has_truth = "truth" in self.rows[0]
        self.filters = (["all"] + sorted({c for r in self.rows for c in r["cats"]}) + MISS_FILTERS
                        + (["truth: ball", "truth: no ball", "truth changed by review"] if self.has_truth else []))
        self._bg_map = {s: self._bg_index(s) for s in self.sources}
        self._bgs = {}

    def _bg_index(self, sub):
        """{seq: bg file} from the original recording's index.txt if it is there, else None:
        then a frame uses the newest background learned at or before it."""
        src = next(r["source"] for r in self.rows if r["src"] == sub)
        idx = os.path.join(os.path.dirname(self.d), src, "index.txt")
        if not os.path.exists(idx):
            return None
        m = {}
        for line in open(idx):
            if not line.startswith("#"):
                f = line.split()
                m[int(f[3])] = f[2]
        return m

    def bg_file(self, r):
        m = self._bg_map[r["src"]]
        if m and r["seq"] in m:
            return m[r["seq"]]
        bgs = sorted(f for f in os.listdir(os.path.join(self.d, r["src"])) if f.startswith("bg_"))
        older = [f for f in bgs if int(f[3:9]) <= r["seq"]]
        return (older or bgs)[-1]

    def background(self, r, version):
        key = (r["src"], self.bg_file(r), version)
        if key not in self._bgs:
            self._bgs[key] = D.Background(D.read_pgm(os.path.join(self.d, *key[:2])), version)
        return self._bgs[key], key[1]

    def frame(self, r):
        return D.read_pgm(os.path.join(self.d, r["file"]))

    def keep(self, r, f):
        has_ball = r["ball"] is not None
        h1, h2 = r["v1_hit"] == "1", r["v2_hit"] == "1"
        t = r.get("truth", "")
        return {"all": True, "v1 miss": has_ball and not h1, "v2 miss": has_ball and not h2,
                "v1 miss, v2 hit": has_ball and h2 and not h1, "v2 miss, v1 hit": has_ball and h1 and not h2,
                "truth: ball": t == "ball", "truth: no ball": t == "no ball",
                "truth changed by review": r.get("truth_src", "") in ("haiku", "sonnet") and t == "ball",
                }.get(f, f in r["cats"])

    def list_text(self, r):
        run = r["src"].split("__")[0].replace("2026-12-01_", "")
        hits = ("1" if r["v1_hit"] == "1" else "·") + ("2" if r["v2_hit"] == "1" else "·")
        return f"{run} {r['src'][-1]} {r['seq']:5d} {hits if r['ball'] else '  '} {r['categories']}"


class RawRecording:
    """A folder of camera folders with <W>_<time>.raw: 8-bit frames back to back (record_ball.sh)."""
    kind, version, flip = "raw", 3, True

    def __init__(self, d):
        self.d = d
        self.streams = {}
        for raw in sorted(glob.glob(os.path.join(d, "*", "*.raw"))):
            cam, stem = os.path.basename(os.path.dirname(raw)), os.path.basename(raw)[:-4]
            txt = open(raw[:-4] + ".txt").read().split() if os.path.exists(raw[:-4] + ".txt") else []
            w, h = map(int, txt[0].split("x")) if txt else (int(stem.split("_")[0]), int(stem.split("_")[0]) * 5 // 8)
            fps = float(txt[1]) if len(txt) > 1 else 20.0
            frames = np.memmap(raw, np.uint8, "r").reshape(-1, h, w)
            pts = raw[:-4] + ".pts"
            t = np.loadtxt(pts, comments="#") if os.path.exists(pts) else np.arange(len(frames)) * 1000 / fps
            name = f"{cam} {w}x{h} {fps:g} fps ({stem})"
            self.streams[name] = dict(frames=frames, t=t, fps=fps, w=w, h=h)
        self.sources = list(self.streams)
        self.rows = []
        for name, s in self.streams.items():
            for i in range(len(s["frames"])):
                self.rows.append(dict(src=name, seq=i, t_ms=float(s["t"][i]), file=f"{name.split()[0]}/{name.split('(')[1][:-1]}#{i}",
                                      cats=["background"] if s["t"][i] < BG_S * 1000 else [], ball=None, laser=None,
                                      v1=[], v2=[]))
        self.has_truth = False
        self.filters = ["all", "background", "after background"]
        self._bgs = {}

    def background(self, r, version):
        key = (r["src"], version)
        if key not in self._bgs:
            s = self.streams[r["src"]]
            n = max(1, int(np.sum(s["t"] < BG_S * 1000)))
            self._bgs[key] = D.Background(np.median(s["frames"][:n], axis=0).astype(np.uint8), version)
        return self._bgs[key], f"median of the first {BG_S:g} s"

    def frame(self, r):
        return np.asarray(self.streams[r["src"]]["frames"][r["seq"]])

    def keep(self, r, f):
        return f == "all" or (f == "background") == ("background" in r["cats"])

    def list_text(self, r):
        return f"{r['src'].split()[0]} {r['src'].split()[1]:>8s} {r['seq']:5d}  {r['t_ms'] / 1000:6.2f} s"


def find_sets():
    out = {}
    for d in sorted(glob.glob(os.path.join(REC, "*"))):
        if os.path.exists(os.path.join(d, "labels.csv")):
            out[os.path.basename(d)] = (LabelledSet, d)
        elif glob.glob(os.path.join(d, "*", "*.raw")):
            out[os.path.basename(d)] = (RawRecording, d)
    return out


def open_set(d):
    if os.path.exists(os.path.join(d, "labels.csv")):
        return LabelledSet(d)
    if glob.glob(os.path.join(d, "*", "*.raw")):
        return RawRecording(d)
    sys.exit(f"{d}: neither labels.csv nor */*.raw (unpack .raw.zst with zstd -d first)")


class Viewer:
    def __init__(self, root, sets, first):
        self.root, self.sets = root, sets
        self.view, self.stretch, self.playing = 0, True, False
        self.show = {k: tk.BooleanVar(value=k != "live") for k in ("ref", "laser", "v1", "v2", "live")}
        sh = root.winfo_screenheight()
        self.zoom = 2 if sh >= 1100 else 1.5 if sh >= 850 else 1
        self.cur_img = self.cur_bg = None
        self.rendered = None
        self._live_cache = {}
        self._open = {}

        left = ttk.Frame(root, padding=4)
        left.pack(side="left", fill="y")
        ttk.Label(left, text="Set").pack(anchor="w")
        self.setbox = ttk.Combobox(left, state="readonly", width=44, values=list(sets))
        self.setbox.pack(fill="x")
        ttk.Label(left, text="Source").pack(anchor="w", pady=(6, 0))
        self.src = ttk.Combobox(left, state="readonly", width=44)
        self.src.pack(fill="x")
        ttk.Label(left, text="Filter").pack(anchor="w", pady=(6, 0))
        self.flt = ttk.Combobox(left, state="readonly", width=44)
        self.flt.pack(fill="x")
        row = ttk.Frame(left)
        row.pack(fill="x", pady=(6, 0))
        ttk.Label(row, text="Detector (live, thresholds)").pack(side="left")
        self.ver = ttk.Combobox(row, state="readonly", width=4, values=["v1", "v2", "v3"])
        self.ver.pack(side="left", padx=4)
        self.count = ttk.Label(left, text="")
        self.count.pack(anchor="w", pady=(6, 2))
        lf = ttk.Frame(left)
        lf.pack(fill="both", expand=True)
        self.lb = tk.Listbox(lf, width=46, font=("Consolas", 9), activestyle="none", exportselection=False)
        sb = ttk.Scrollbar(lf, command=self.lb.yview)
        self.lb.config(yscrollcommand=sb.set)
        self.lb.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        tg = ttk.Frame(left)
        tg.pack(fill="x", pady=4)
        for i, (k, name) in enumerate([("ref", "1 ref"), ("laser", "2 laser"), ("v1", "3 v1"), ("v2", "4 v2"),
                                       ("live", "5 live")]):
            ttk.Checkbutton(tg, text=name, variable=self.show[k], command=self.render).grid(row=0, column=i)

        right = ttk.Frame(root, padding=4)
        right.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(right, width=int(640 * self.zoom), height=int(400 * self.zoom),
                                bg="black", highlightthickness=0)
        self.canvas.pack(anchor="nw")
        self.info = tk.Label(right, justify="left", anchor="nw", font=("Consolas", 10))
        self.info.pack(fill="x", anchor="w", pady=(4, 0))
        self.pix = tk.Label(right, justify="left", anchor="w", font=("Consolas", 10), fg="#555")
        self.pix.pack(fill="x", anchor="w")
        tk.Label(right, anchor="w", fg="#777", font=("Segoe UI", 9),
                 text="←/→ step  PgUp/PgDn ±10  Home/End  Space play  m view  c contrast  z zoom  r rotate  "
                      "1–5 overlays  s save PNG").pack(fill="x", anchor="w")

        self.setbox.bind("<<ComboboxSelected>>", lambda e: self.load_set(self.setbox.get()))
        self.src.bind("<<ComboboxSelected>>", lambda e: self.refilter())
        self.flt.bind("<<ComboboxSelected>>", lambda e: self.refilter())
        self.ver.bind("<<ComboboxSelected>>", lambda e: self.load())
        self.lb.bind("<<ListboxSelect>>", lambda e: self.load())
        self.canvas.bind("<Motion>", self.hover)
        b = root.bind
        b("<Right>", lambda e: self.step(1))
        b("<Left>", lambda e: self.step(-1))
        b("<Next>", lambda e: self.step(10))
        b("<Prior>", lambda e: self.step(-10))
        b("<Home>", lambda e: self.goto(0))
        b("<End>", lambda e: self.goto(len(self.idx) - 1))
        b("<space>", lambda e: self.toggle_play())
        b("m", lambda e: self.set_view((self.view + 1) % len(VIEWS)))
        b("c", lambda e: self.toggle_stretch())
        b("z", lambda e: self.cycle_zoom())
        b("r", lambda e: self.toggle_flip())
        b("s", lambda e: self.save())
        for i, k in enumerate(("ref", "laser", "v1", "v2", "live"), 1):
            b(str(i), lambda e, k=k: (self.show[k].set(not self.show[k].get()), self.render()))
        self.setbox.set(first)
        self.load_set(first)

    # sets, list and navigation
    def load_set(self, name):
        if name not in self._open:
            cls, d = self.sets[name]
            self._open[name] = cls(d)
        self.ds = self._open[name]
        self.flip = self.ds.flip
        self.ver.set(f"v{self.ds.version}")
        self.root.title(f"detection data: {name}")
        self.src["values"] = ["all"] + self.ds.sources
        self.src.current(0)
        self.flt["values"] = self.ds.filters
        self.flt.current(0)
        self.refilter()

    def refilter(self):
        s, f = self.src.get(), self.flt.get()
        self.idx = [i for i, r in enumerate(self.ds.rows) if (s == "all" or r["src"] == s) and self.ds.keep(r, f)]
        self.lb.delete(0, "end")
        for i in self.idx:
            self.lb.insert("end", self.ds.list_text(self.ds.rows[i]))
        extra = "   (hits: 1 = v1, 2 = v2)" if self.ds.kind == "labelled" else ""
        self.count.config(text=f"{len(self.idx)} of {len(self.ds.rows)} frames{extra}")
        self.goto(0)

    def goto(self, k):
        if not self.idx:
            self.canvas.delete("all")
            self.info.config(text="no frames")
            return
        k = max(0, min(k, len(self.idx) - 1))
        self.lb.selection_clear(0, "end")
        self.lb.selection_set(k)
        self.lb.activate(k)
        self.lb.see(k)
        self.load()

    def pos(self):
        sel = self.lb.curselection()
        return sel[0] if sel else 0

    def step(self, d):
        self.goto(self.pos() + d)

    def toggle_play(self):
        self.playing = not self.playing
        if self.playing:
            self._tick()

    def _tick(self):
        if not self.playing:
            return
        if self.pos() >= len(self.idx) - 1:
            self.playing = False
            return
        self.step(1)
        self.root.after(80, self._tick)

    def set_view(self, v):
        self.view = v
        self.render()

    def toggle_stretch(self):
        self.stretch = not self.stretch
        self.render()

    def toggle_flip(self):
        self.flip = not self.flip
        self.render()

    def cycle_zoom(self):
        zs = [1, 1.5, 2]
        self.zoom = zs[(zs.index(self.zoom) + 1) % len(zs)] if self.zoom in zs else 1
        self.canvas.config(width=int(640 * self.zoom), height=int(400 * self.zoom))
        self.render()

    # drawing
    def version(self):
        return int(self.ver.get()[1])

    def load(self):
        if not self.idx:
            return
        self.row = self.ds.rows[self.idx[self.pos()]]
        self.cur_img = self.ds.frame(self.row)
        self.cur_bg, self.cur_bg_name = self.ds.background(self.row, self.version())
        self.render()

    def live_blobs(self):
        key = (id(self.ds), self.row["src"], self.row["seq"], self.version())
        if key not in self._live_cache:
            spot = self.row["laser"]
            if spot is None and self.ds.kind == "raw":
                spot = D.spot_peak(self.cur_img)
            self._live_cache[key] = [(b[0], b[1], b[2], b[4]) for b in D.detect(self.cur_img, self.cur_bg, spot)]
        return self._live_cache[key]

    def base_image(self):
        img, b = self.cur_img.astype(np.float64), self.cur_bg
        v = VIEWS[self.view]
        if v == "frame / background":
            g = np.clip(img * 128 / np.maximum(b.bg, 1), 0, 255)
            return Image.fromarray(g.astype(np.uint8)).convert("RGB")
        src = b.bg.astype(np.float64) if v == "background" else img
        if self.stretch:
            lo, hi = np.percentile(src, (1, 99.5))
            src = np.clip((src - lo) * 255 / max(hi - lo, 1), 0, 255)
        rgb = np.repeat(src.astype(np.uint8)[:, :, None], 3, axis=2)
        if v == "thresholds":
            px = self.cur_img.astype(np.int64)
            off = b.thr == 0
            rgb[off] = (rgb[off] * 0.5 + np.array([0, 0, 120])).astype(np.uint8)
            rgb[px < b.thr] = (200, 30, 30)
            rgb[px < b.thr2] = (255, 230, 0)
        return Image.fromarray(rgb)

    def scale(self):
        return self.zoom * 640 / self.cur_img.shape[1]

    def to_screen(self, u, v):
        h, w = self.cur_img.shape
        if self.flip:
            u, v = w - 1 - u, h - 1 - v
        s = self.scale()
        return u * s, v * s

    def render(self):
        if self.cur_img is None:
            return
        h, w = self.cur_img.shape
        s = self.scale()
        im = self.base_image()
        if self.flip:
            im = im.transpose(Image.Transpose.ROTATE_180)
        im = im.resize((int(w * s), int(h * s)), Image.Resampling.NEAREST)
        dr = ImageDraw.Draw(im)
        r = self.row

        def blobs(bl, col, dy):
            for u, v, n, p in bl:
                half = max(4, np.sqrt(n) / 2) * s
                x, y = self.to_screen(u, v)
                dr.rectangle([x - half, y - half, x + half, y + half], outline=col, width=2)
                dr.text((x + half + 2, y - half + dy), f"p{p} {n}", fill=col)

        if self.show["ref"].get() and r["ball"]:
            x, y = self.to_screen(*r["ball"])
            dr.ellipse([x - TOL * s, y - TOL * s, x + TOL * s, y + TOL * s], outline=COL["ref"], width=1)
            dr.line([x - 4, y, x + 4, y], fill=COL["ref"])
            dr.line([x, y - 4, x, y + 4], fill=COL["ref"])
        if self.show["laser"].get() and r["laser"]:
            x, y = self.to_screen(*r["laser"])
            dr.line([x - 8, y - 8, x + 8, y + 8], fill=COL["laser"], width=2)
            dr.line([x - 8, y + 8, x + 8, y - 8], fill=COL["laser"], width=2)
        if self.show["v1"].get():
            blobs(r["v1"], COL["v1"], 0)
        if self.show["v2"].get():
            blobs(r["v2"], COL["v2"], 11)
        live = self.live_blobs() if self.show["live"].get() else None
        if live is not None:
            blobs(live, COL["live"], 22)

        self.rendered = im
        self.tkimg = ImageTk.PhotoImage(im)
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self.tkimg)

        fmt = lambda bl: "  ".join(f"({u:.0f},{v:.0f}) {n}px p{p}" for u, v, n, p in bl) or "-"  # noqa: E731
        flags = [f"view: {VIEWS[self.view]}"] + (["stretched"] if self.stretch and self.view != 2 else []) \
            + (["rotated 180"] if self.flip else [])
        if self.ds.kind == "raw":
            lines = [f"{r['src']}   frame {r['seq']}   t = {r['t_ms'] / 1000:.3f} s   {w}x{h}",
                     f"background: {self.cur_bg_name}   {'  '.join(flags)}"]
        else:
            ball = f"({r['ball'][0]:.1f}, {r['ball'][1]:.1f}) {r['ball_ref']}" if r["ball"] else "none"
            laser = (f"({r['laser'][0]:.0f}, {r['laser'][1]:.0f}) status {r['spot_status']}" if r["laser"]
                     else f"none (status {r['spot_status']})")
            lines = [f"{r['file']}   background {self.cur_bg_name}   {'  '.join(flags)}",
                     f"categories {r['categories']}   ball {ball}   laser {laser}"]
            if self.ds.has_truth:
                lines.append(f"truth {r['truth'] or '?'}   from {r['truth_src'] or '-'}   "
                             f"{' '.join(x for x in (r['truth_how'], r['truth_conf']) if x)}   {r['truth_notes']}")
            lines += [f"v1 {'HIT ' if r['v1_hit'] == '1' else 'miss' if r['ball'] else '    '}  {fmt(r['v1'])}",
                      f"v2 {'HIT ' if r['v2_hit'] == '1' else 'miss' if r['ball'] else '    '}  {fmt(r['v2'])}"]
        if live is not None:
            lines.append(f"live v{self.version()}   {fmt(live)}")
        self.info.config(text="\n".join(lines))

    def hover(self, e):
        if self.cur_img is None:
            return
        h, w = self.cur_img.shape
        s = self.scale()
        u, v = int(e.x / s), int(e.y / s)
        if self.flip:
            u, v = w - 1 - u, h - 1 - v
        if not (0 <= u < w and 0 <= v < h):
            return
        b = self.cur_bg
        self.pix.config(text=f"({u}, {v})  frame {self.cur_img[v, u]}  background {b.bg[v, u]}  "
                             f"thr {b.thr[v, u]}  core {b.thr2[v, u]}  streak {b.thr3[v, u]}")

    def save(self):
        if self.rendered is None:
            return
        out = os.path.join(self.ds.d, "views")
        os.makedirs(out, exist_ok=True)
        stem = self.row["file"].replace("/", "__").replace("#", "_").replace(".pgm", "")
        name = f"{stem}_{VIEWS[self.view].split()[0]}.png"
        self.rendered.save(os.path.join(out, name))
        self.pix.config(text=f"saved views/{name}")


def main():
    sets = find_sets()
    if len(sys.argv) > 1:
        d = os.path.abspath(sys.argv[1])
        open_set(d)                                   # exits with a message if it is neither kind
        first = os.path.basename(d)
        sets.setdefault(first, (LabelledSet if os.path.exists(os.path.join(d, "labels.csv")) else RawRecording, d))
    elif sets:
        first = list(sets)[-1]
    else:
        sys.exit(f"no labelled sets or raw recordings under {REC}")
    root = tk.Tk()
    Viewer(root, sets, first)
    root.mainloop()


if __name__ == "__main__":
    main()
