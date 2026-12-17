"""recal.py's vectorised model must match stereo.Stereo / galvo.Calibration point by point (the fit
was rewritten for speed on 2026-12-17: 7.3 -> 0.5 s on the Pi 4B, same results).
usage: python3 tools/stereo/test_recal.py"""
import json
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import galvo as gv  # noqa: E402
import recal  # noqa: E402
import stereo  # noqa: E402

CALIB = os.path.join(HERE, "..", "..", "calib", "galvo-2026-12-15d-fast")


class VectorisedModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.S = stereo.Stereo.from_json(os.path.join(CALIB, "stereo.json"))
        with open(os.path.join(CALIB, "galvo.json")) as f:
            cls.cal = gv.Calibration.from_dict(json.load(f))
        cls.cal.hyst = np.array([1e-3, -2e-3])               # exercise the approach-sign term too
        rng = np.random.default_rng(3)
        cls.V = rng.uniform(1, 9, (40, 2))
        cls.Sd = rng.choice([-1.0, 0.0, 1.0], (40, 2))
        # spots as the cameras would see points on a wall ~2.6 m away, plus pixel noise
        P = np.c_[rng.uniform(-800, 800, 40), rng.uniform(-500, 500, 40), rng.uniform(2400, 2800, 40)]
        cls.UV = np.stack(cls.S.project(P), 1) + rng.normal(0, 0.5, (40, 4))

    def test_beams(self):
        o, d = recal.beams(self.cal, self.V, self.Sd)
        for i, (v, s) in enumerate(zip(self.V, self.Sd)):
            o1, d1 = self.cal.beam(*v, s)
            np.testing.assert_allclose(o[i], np.ravel(o1), atol=1e-9)
            np.testing.assert_allclose(d[i], np.ravel(d1), atol=1e-12)

    def test_spots(self):
        S = recal._mk(self.S, self.S.pitch + 0.01, self.S.yaw, self.S.roll - 0.02)   # a turned camera B
        pts = recal._Spots(self.S, self.UV)
        np.testing.assert_allclose(pts.epipolar_px(S), S.epipolar_px(*self.UV.T), atol=1e-9)
        P0, g0 = S.triangulate(*self.UV.T)
        P1, g1 = pts.triangulate(S)
        np.testing.assert_allclose(P1, P0, atol=1e-8)
        np.testing.assert_allclose(g1, g0, atol=1e-8)

    def test_beam_miss(self):
        P, _ = self.S.triangulate(*self.UV.T)
        m, comp = recal.beam_miss_mrad(self.cal, self.V, self.Sd, P)
        for i, (v, s, p) in enumerate(zip(self.V, self.Sd, P)):     # the per-point form it replaced
            o, d = [np.ravel(x) for x in self.cal.beam(*v, s)]
            d = d / np.linalg.norm(d)
            w = p - o
            perp = (w - (w @ d) * d) / np.linalg.norm(w) * 1e3
            np.testing.assert_allclose(comp[i], perp, atol=1e-9)
            self.assertAlmostEqual(m[i], np.linalg.norm(perp), places=9)


if __name__ == "__main__":
    unittest.main()
