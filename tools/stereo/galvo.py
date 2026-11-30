"""Two-mirror galvo model and the galvo fit (docs/calibration.md, steps 2 and 3).

Geometry from the CAD (llts_head.scad), CAD frame X right, Y forward, Z up:
  - laser comes in along +X at the lower mirror's height and hits the lower mirror M1 at (0, 0, 31.5)
  - M1 turns about Y (its motor sticks out backward) and sends the beam up (+Z): horizontal scan
  - the upper mirror M2 at (0, 0, 42) turns about X and sends the beam forward (+Y): vertical scan
  - mirror spacing 10.5 mm (CAD; the doc asks for a caliper check)
Everything is converted into camera A's frame, where the triangulated spots live.

Fitted numbers (4): per mirror, mirror angle = gain * (dac_volts - offset). The optical angle is
twice the mirror angle. Which DAC channel drives which mirror is found from the data.
"""
import numpy as np

import stereo as st

M1_CAD = np.array([0.0, 0.0, 31.5])
M2_CAD = np.array([0.0, 0.0, 42.0])
LASER_DIR_CAD = np.array([1.0, 0.0, 0.0])
N1_CAD = np.array([-1.0, 0.0, 1.0]) / np.sqrt(2)     # +X in -> +Z out
N2_CAD = np.array([0.0, 1.0, -1.0]) / np.sqrt(2)     # +Z in -> +Y out
AX1_CAD = np.array([0.0, 1.0, 0.0])
AX2_CAD = np.array([1.0, 0.0, 0.0])


def rodrigues(axis, a):
    axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def reflect(d, n):
    return d - 2 * (d @ n) * n


def hit_plane(o, d, p, n):
    return o + d * ((p - o) @ n) / (d @ n)


class Galvo:
    """Geometry in camera A's frame. laser_tilt (yaw, pitch) in rad and laser_shift (y, z) in mm
    move the incoming beam, for simulating a re-inserted laser. roll (rad) turns the whole
    galvo + laser about the nominal exit beam (CAD +Y through M2): the "galvo roll" of the doc,
    which also stands for camera A turned about its own axis."""

    def __init__(self, laser_tilt=(0.0, 0.0), laser_shift=(0.0, 0.0), mirror_gap=10.5, roll=0.0):
        self.roll = roll
        m2 = M1_CAD + np.array([0, 0, mirror_gap])
        d = rodrigues(np.array([0, 0, 1.0]), laser_tilt[0]) @ rodrigues(np.array([0, 1.0, 0]), laser_tilt[1]) @ LASER_DIR_CAD
        o = M1_CAD + np.array([-60.0, laser_shift[0], laser_shift[1]])   # 60 mm before M1
        Rr = rodrigues(np.array([0, 1.0, 0]), roll)
        pt = lambda p: st.cad_to_A(m2 + Rr @ (p - m2))  # noqa: E731
        dr = lambda v: st.dir_cad_to_A(Rr @ v)          # noqa: E731
        self.lo, self.ld = pt(o), dr(d)
        self.m1, self.m2 = pt(M1_CAD), pt(m2)
        self.n1, self.n2 = dr(N1_CAD), dr(N2_CAD)
        self.a1, self.a2 = dr(AX1_CAD), dr(AX2_CAD)

    def beam(self, t1, t2):
        """Mirror angles (rad) -> exit ray (origin on M2, unit direction), camera A frame."""
        n1 = rodrigues(self.a1, t1) @ self.n1
        n2 = rodrigues(self.a2, t2) @ self.n2
        p1 = hit_plane(self.lo, self.ld, self.m1, n1)
        d1 = reflect(self.ld, n1)
        p2 = hit_plane(p1, d1, self.m2, n2)
        return p2, reflect(d1, n2)

    def miss(self, t1, t2, P):
        o, d = self.beam(t1, t2)
        w = P - o
        return w - (w @ d) * d

    def angles_for(self, P, guess=(0.0, 0.0)):
        """Mirror angles that put the beam through point P (Gauss-Newton)."""
        t = np.array(guess, float)
        for _ in range(30):
            r = self.miss(*t, P)
            J = np.stack([(self.miss(t[0] + 1e-6, t[1], P) - r) / 1e-6,
                          (self.miss(t[0], t[1] + 1e-6, P) - r) / 1e-6], 1)
            step = np.linalg.lstsq(J, -r, rcond=None)[0]
            t += step
            if np.abs(step).max() < 1e-10:
                break
        return t

    def spot_on_plane(self, t1, t2, plane_p, plane_n):
        o, d = self.beam(t1, t2)
        return hit_plane(o, d, plane_p, plane_n)


class Calibration:
    """mirror angle_k = gain_k * (V[chan_k] - offset_k) + hyst_k * s[chan_k]
    k = 0 (M1, horizontal), 1 (M2, vertical). s[c] = +1 if channel c last moved up, -1 if down,
    0 if unknown; hyst_k is half the hysteresis band of mirror k (rad, mechanical)."""

    def __init__(self, gain, offset, chan, galvo=None, hyst=(0.0, 0.0)):
        self.gain, self.offset, self.chan = np.array(gain, float), np.array(offset, float), list(chan)
        self.hyst = np.array(hyst, float)
        self.g = galvo or Galvo()

    def angles(self, vx, vy, s=(0, 0)):
        V = (vx, vy)
        return np.array([self.gain[k] * (V[self.chan[k]] - self.offset[k]) + self.hyst[k] * s[self.chan[k]]
                         for k in (0, 1)])

    def codes(self, t1, t2, s=(0, 0)):
        V = [0.0, 0.0]
        for k, t in enumerate((t1, t2)):
            V[self.chan[k]] = (t - self.hyst[k] * s[self.chan[k]]) / self.gain[k] + self.offset[k]
        return V

    def beam(self, vx, vy, s=(0, 0)):
        return self.g.beam(*self.angles(vx, vy, s))

    def aim(self, P, s=(0, 0), current=None):
        """DAC volts (x, y) that put the beam through P. With `current` (the DAC volts now), the
        approach direction per channel follows from the move itself."""
        V = self.codes(*self.g.angles_for(P), s)
        if current is not None:
            for _ in range(3):
                s = tuple(int(np.sign(V[c] - current[c])) for c in (0, 1))
                V = self.codes(*self.g.angles_for(P), s)
        return V

    def miss_mm(self, vx, vy, P, s=(0, 0)):
        return np.linalg.norm(self.g.miss(*self.angles(vx, vy, s), P))

    def to_dict(self):
        return dict(gain_rad_per_V=self.gain.tolist(), offset_V=self.offset.tolist(),
                    dac_channel_for_mirror=self.chan, roll_deg=float(np.degrees(self.g.roll)),
                    hyst_half_band_rad=self.hyst.tolist())

    @classmethod
    def from_dict(cls, c):
        return cls(c["gain_rad_per_V"], c["offset_V"], c["dac_channel_for_mirror"],
                   Galvo(roll=np.radians(c.get("roll_deg", 0.0))), c.get("hyst_half_band_rad", (0.0, 0.0)))


def mirror_angles(P, galvo):
    return np.array([galvo.angles_for(p) for p in P])


def _channels(T, V):
    c = np.abs(np.corrcoef(np.c_[T, V].T)[:2, 2:])
    chan = [int(np.argmax(c[0])), int(np.argmax(c[1]))]
    assert chan[0] != chan[1], f"channel assignment ambiguous: {c}"
    return chan


def fit(V, P, galvo=None, S=None):
    """Step 2: mirror angles for every spot, then one straight line per mirror (plus a
    hysteresis term if the approach directions S, Nx2 of +-1 per channel, are given).
    V: Nx2 DAC volts (ch0, ch1), P: Nx3 points in A's frame. Returns (Calibration, angles Nx2)."""
    g = galvo or Galvo()
    T = mirror_angles(P, g)
    chan = _channels(T, V)
    gain, off, hyst = [], [], []
    for k in (0, 1):
        x = V[:, chan[k]]
        cols = [x, np.ones_like(x)] + ([S[:, chan[k]]] if S is not None else [])
        coef, *_ = np.linalg.lstsq(np.c_[tuple(cols)], T[:, k], rcond=None)
        gain.append(coef[0])
        off.append(-coef[1] / coef[0])
        hyst.append(coef[2] if S is not None else 0.0)
    return Calibration(gain, off, chan, g, hyst), T


def residual(cal, V, T, S=None):
    S = np.zeros_like(V) if S is None else S
    pred = np.array([cal.angles(*v, s) for v, s in zip(V, S)])
    return T - pred


def fit_with_roll(V, P, S=None):
    """Step 2 plus one number for a rotating residual pattern (galvo roll).
    Roll is found by a 1-D search; for each roll the linear numbers come from fit()."""
    from scipy.optimize import minimize_scalar

    def cost(r):
        cal, T = fit(V, P, Galvo(roll=r), S)
        return (residual(cal, V, T, S) ** 2).sum()

    r = minimize_scalar(cost, bounds=(-0.1, 0.1), method="bounded", options={"xatol": 1e-6}).x
    return fit(V, P, Galvo(roll=r), S)


def refit_offset(cal, V, P, S=None):
    """Step 3: keep gains (and roll, hysteresis), re-fit only the two offsets from a few spots."""
    S = np.zeros_like(V) if S is None else S
    T = mirror_angles(P, cal.g)
    off = [np.mean(V[:, cal.chan[k]] - (T[:, k] - cal.hyst[k] * S[:, cal.chan[k]]) / cal.gain[k]) for k in (0, 1)]
    return Calibration(cal.gain, off, cal.chan, cal.g, cal.hyst)
