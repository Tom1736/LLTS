"""Shared by calib_capture.py and stereo_capture.py: the board and how different two views are."""
import math

import cv2
import numpy as np

PAT = (9, 6)


def features(c, w, h):
    g = c.reshape(PAT[1], PAT[0], 2)
    top, bot = np.linalg.norm(g[0, -1] - g[0, 0]), np.linalg.norm(g[-1, -1] - g[-1, 0])
    lef, rig = np.linalg.norm(g[-1, 0] - g[0, 0]), np.linalg.norm(g[-1, -1] - g[0, -1])
    hull = cv2.convexHull(c.reshape(-1, 2))
    v = g[0, -1] - g[0, 0]
    return dict(cx=float(c[..., 0].mean() / w), cy=float(c[..., 1].mean() / h),
                scale=float(math.sqrt(cv2.contourArea(hull) / (w * h))),
                tx=float((rig - lef) / (rig + lef)), ty=float((bot - top) / (bot + top)),
                ang=float(math.atan2(v[1], v[0]) % math.pi))


def distance(a, b):
    da = abs(a["ang"] - b["ang"]); da = min(da, math.pi - da)
    return max(math.hypot(a["cx"] - b["cx"], a["cy"] - b["cy"]) / 0.08,
               abs(math.log(a["scale"] / b["scale"])) / 0.2,
               abs(a["tx"] - b["tx"]) / 0.05, abs(a["ty"] - b["ty"]) / 0.05, da / 0.2)
