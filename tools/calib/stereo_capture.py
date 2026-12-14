"""Stereo views for docs/calibration.md step 1: the tablet board seen by BOTH cameras at once.

Needs live.py running on both Pis (stereo_calibrate.sh starts it). Fetches both cameras' newest
frames side by side; a pair is saved only when both see the whole 9x6 board, it has not moved in
either camera since the previous fetch (max corner motion STILL_PX), and it differs enough from
every saved pair (position, size, tilt in camera A). Status goes to both Pis' pages.
Camera names as in the stereo calibration: A = Pi 3B (left), B = Pi 4B (right).
Usage: python3 stereo_capture.py <ip A> <ip B> <outdir> [target pairs (20)]
Writes <outdir>/A_###.jpg, B_###.jpg, pair_###.json (corners of both).
"""
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calib_capture_lib import PAT, distance, features  # noqa: E402

IPA, IPB, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
TARGET = int(sys.argv[4]) if len(sys.argv) > 4 else 20
STILL_PX = 1.0
os.makedirs(OUT, exist_ok=True)


def fetch(ip, res, k):
    try:
        with urllib.request.urlopen(f"http://{ip}:8000/frame.jpg", timeout=5) as r:
            res[k] = r.read()
    except OSError as e:
        res[k] = e


def post(ip, **s):
    try:
        req = urllib.request.Request(f"http://{ip}:8000/status", json.dumps(s).encode(),
                                     {"Content-Type": "application/json"})
        urllib.request.urlopen(req, timeout=2).read()
    except OSError:
        pass


def find(jpg):
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
    ok, c = cv2.findChessboardCornersSB(img, PAT, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
    return img, (c if ok else None)


saved = []
for f in sorted(os.listdir(OUT)):                     # resume
    if f.startswith("pair_") and f.endswith(".json"):
        saved.append(json.load(open(os.path.join(OUT, f)))["featA"])
prev, last_save, last_print = {"A": None, "B": None}, 0, 0
while True:
    res = {}
    th = [threading.Thread(target=fetch, args=(ip, res, k)) for k, ip in (("A", IPA), ("B", IPB))]
    [t.start() for t in th]
    [t.join() for t in th]
    if any(isinstance(v, Exception) for v in res.values()):
        print("fetch:", res, flush=True)
        time.sleep(1)
        continue
    img, c = {}, {}
    for k in "AB":
        img[k], c[k] = find(res[k])
    seen = [k for k in "AB" if c[k] is not None]
    if len(seen) < 2:
        missing = " und ".join(k for k in "AB" if c[k] is None)
        msg, color = f"Brett nicht in Kamera {missing} – für BEIDE ganz ins Bild", "#f86"
        prev = {k: c[k] for k in "AB"}
    else:
        moved = max(np.abs(c[k] - prev[k]).max() if prev[k] is not None else 99 for k in "AB")
        prev = dict(c)
        h, w = img["A"].shape
        fA = features(c["A"], w, h)
        if moved > STILL_PX:
            msg, color = "In beiden erkannt – stillhalten …", "#fd5"
        elif saved and min(distance(fA, s) for s in saved) < 0.4:
            msg, color = "Schon ähnlich – andere Stelle, Abstand oder Neigung", "#fd5"
        elif time.time() - last_save > 0.8:
            n = len(saved) + 1
            for k in "AB":
                open(os.path.join(OUT, f"{k}_{n:03d}.jpg"), "wb").write(res[k])
            json.dump({"featA": fA, "A": c["A"].reshape(-1, 2).tolist(), "B": c["B"].reshape(-1, 2).tolist(),
                       "size": [w, h]}, open(os.path.join(OUT, f"pair_{n:03d}.json"), "w"))
            saved.append(fA)
            last_save = time.time()
            msg, color = f"✓ Paar {n} gespeichert", "#2f6"
            print(f"saved pair {n}", flush=True)
    hint = " | FERTIG – genug Paare" if len(saved) >= TARGET else \
        " | weiter: nah/fern (0.7–2.5 m), links/rechts, gekippt"
    for ip in (IPA, IPB):
        post(ip, n=len(saved), msg=msg + hint, color=color, grid=[[0] * 3] * 3, tilted=0)
    if time.time() - last_print > 2:
        last_print = time.time()
        print(time.strftime("%H:%M:%S"), f"{len(saved)} pairs:", msg, flush=True)
