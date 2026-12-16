"""Stereo model in camera A's frame (docs/calibration.md: positions from the CAD, angles measured).

Camera A = Pi 3B (left), the reference: its frame is the frame of every 3D point.
Camera B = Pi 4B (right). Its pose is the CAD pose plus three small rotations
(pitch, yaw, roll about B's own x, y, z axes) that the stereo step fits.

CAD frame (cad/head-mount/llts_head.scad): X right seen from behind, Y forward, Z up, origin under
the lower galvo mirror. Lenses at (-/+82.5, 30, 32), turned 3.3 deg inward (toe_in), mounted
upside down, so image x points to the left and image y points up.

Camera frame (OpenCV): x = image right, y = image down, z = optical axis, units mm.
"""
import json
import os

import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
CAM_SPACING = 165.0
TOE_IN = np.radians(3.3)
LENS_Y, LENS_Z = 30.0, 32.0


def rotx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# camera axes in the CAD frame for an upside-down camera looking along +Y: x left, y up, z forward
_UPSIDE_DOWN = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float).T   # columns = x_c, y_c, z_c


def cad_pose(side):
    """side -1 = left (A), +1 = right (B). Returns (R cam->CAD, centre in CAD)."""
    R = rotz(side * TOE_IN) @ _UPSIDE_DOWN
    return R, np.array([side * CAM_SPACING / 2, LENS_Y, LENS_Z])


R_A_CAD, C_A_CAD = cad_pose(-1)
R_B_CAD, C_B_CAD = cad_pose(+1)


def cad_to_A(p):
    """Point(s) from the CAD frame into camera A's frame."""
    return (np.asarray(p, float) - C_A_CAD) @ R_A_CAD


def dir_cad_to_A(d):
    return np.asarray(d, float) @ R_A_CAD


def load_intrinsics(path):
    with open(path) as f:
        c = json.load(f)
    return np.array(c["K"], float), np.array(c["dist"], float)


ZERO_CAL = os.path.join(ROOT, "calib", "zero-2026-11-02", "calibration.json")


def undistort(u, v, K, dist, iters=30):
    """Pixels -> normalised undistorted coordinates (inverse of the OpenCV 5-term model)."""
    k1, k2, p1, p2, k3 = dist
    xd = (np.asarray(u, float) - K[0, 2]) / K[0, 0]
    yd = (np.asarray(v, float) - K[1, 2]) / K[1, 1]
    x, y = xd.copy(), yd.copy()
    for _ in range(iters):
        r2 = x * x + y * y
        rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
        x = (xd - (2 * p1 * x * y + p2 * (r2 + 2 * x * x))) / rad
        y = (yd - (p1 * (r2 + 2 * y * y) + 2 * p2 * x * y)) / rad
    return x, y


def distort(x, y, K, dist):
    """Normalised coordinates -> pixels."""
    k1, k2, p1, p2, k3 = dist
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]


class Stereo:
    """pitch, yaw, roll: camera B's rotation corrections in radians (about B's x, y, z)."""

    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0, cal_A=ZERO_CAL, cal_B=ZERO_CAL):
        self.KA, self.dA = load_intrinsics(cal_A)
        self.KB, self.dB = load_intrinsics(cal_B)
        self.cal_A, self.cal_B = cal_A, cal_B
        self.set_rotation(pitch, yaw, roll)

    def set_rotation(self, pitch, yaw, roll):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll
        RB = R_B_CAD @ rotx(pitch) @ roty(yaw) @ rotz(roll)        # B -> CAD
        self.R = R_A_CAD.T @ RB                                  # B -> A
        self.t = R_A_CAD.T @ (C_B_CAD - C_A_CAD)                 # B's centre in A
        tx = np.array([[0, -self.t[2], self.t[1]], [self.t[2], 0, -self.t[0]],
                       [-self.t[1], self.t[0], 0]])
        self.E = tx @ self.R                                     # xA^T E xB = 0

    @classmethod
    def from_json(cls, path):
        with open(path) as f:
            c = json.load(f)
        return cls(np.radians(c["pitch_deg"]), np.radians(c["yaw_deg"]), np.radians(c["roll_deg"]),
                   os.path.join(ROOT, c["cal_A"]), os.path.join(ROOT, c["cal_B"]))

    def rays(self, uA, vA, uB, vB):
        xa, ya = undistort(uA, vA, self.KA, self.dA)
        xb, yb = undistort(uB, vB, self.KB, self.dB)
        dA = np.stack([xa, ya, np.ones_like(xa)], -1)
        dB = np.stack([xb, yb, np.ones_like(xb)], -1) @ self.R.T
        return dA / np.linalg.norm(dA, axis=-1, keepdims=True), dB / np.linalg.norm(dB, axis=-1, keepdims=True)

    def triangulate(self, uA, vA, uB, vB):
        """Midpoint triangulation. Returns (points Nx3 in A's frame, ray gap in mm)."""
        dA, dB = self.rays(uA, vA, uB, vB)
        w = -self.t
        b = (dA * dB).sum(-1)
        d, e = dA @ w, dB @ w
        den = 1 - b * b
        s = (b * e - d) / den
        u = (e - b * d) / den
        p1 = s[..., None] * dA
        p2 = self.t + u[..., None] * dB
        return (p1 + p2) / 2, np.linalg.norm(p1 - p2, axis=-1)

    def epipolar_px(self, uA, vA, uB, vB):
        """Signed distance of B's point from the epipolar line of A's point, in B's pixels."""
        xa, ya = undistort(uA, vA, self.KA, self.dA)
        xb, yb = undistort(uB, vB, self.KB, self.dB)
        a = np.stack([xa, ya, np.ones_like(xa)], -1)
        b = np.stack([xb, yb, np.ones_like(xb)], -1)
        line = a @ self.E                       # line in B's normalised image
        return (line * b).sum(-1) / np.hypot(line[..., 0], line[..., 1]) * self.KB[1, 1]

    def project(self, P):
        """3D points in A's frame -> pixels in A and in B."""
        P = np.atleast_2d(P)
        uA, vA = distort(P[:, 0] / P[:, 2], P[:, 1] / P[:, 2], self.KA, self.dA)
        Q = (P - self.t) @ self.R               # into B's frame
        uB, vB = distort(Q[:, 0] / Q[:, 2], Q[:, 1] / Q[:, 2], self.KB, self.dB)
        return uA, vA, uB, vB
