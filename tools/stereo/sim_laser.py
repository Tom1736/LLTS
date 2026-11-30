"""What a re-inserted laser does to the aim, and whether step 3 (re-fit only the two galvo
offsets from a few spots on the wall) puts it right. Model only, using a fitted calibration.

The "true" system gets an incoming beam that is tilted (yaw = in the horizontal plane, pitch =
vertical) and/or shifted (y = forward/back, z = up/down) against the CAD. The calibrated model
still assumes the CAD beam. Step 3 is simulated with 5 spots on the measured wall plane.
Aim error = distance between the target and the beam the true system produces with the codes the
model asked for, for targets at 0.5 m (the wall), 1.5 m and 3 m across the scan field.

usage: python3 sim_laser.py calib/<name>
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galvo as gv  # noqa: E402
import stereo as st  # noqa: E402

STEP3_CODES = [(5, 5), (3, 3), (7, 3), (3, 7), (7, 7)]


def load(name):
    c = json.load(open(os.path.join(st.ROOT, name, "galvo.json")))
    return gv.Calibration.from_dict(c), c


def targets(cal, dist, half_deg=14, n=5):
    """Points at range `dist` from M2 on a grid of beam directions (nominal model)."""
    out = []
    for a in np.radians(np.linspace(-half_deg, half_deg, n)):
        for b in np.radians(np.linspace(-half_deg * 0.7, half_deg * 0.7, n)):
            o, d = cal.g.beam(a / 2, b / 2)
            out.append(o + dist * d)
    return np.array(out)


def aim_error(cal_model, cal_true, P):
    miss = []
    for p in P:
        v = cal_model.aim(p)
        miss.append(np.linalg.norm(cal_true.g.miss(*cal_true.angles(*v), p)))
    return np.array(miss)


def main():
    name = sys.argv[1]
    cal, meta = load(name)
    wall = json.load(open(os.path.join(st.ROOT, name, "wall.json")))
    wp, wn = np.array(wall["point"]), np.array(wall["normal"])
    cases = [("none", (0, 0), (0, 0))]
    for deg in (0.5, 1.0, 2.0):
        cases += [(f"yaw {deg:+.1f} deg", (np.radians(deg), 0), (0, 0)),
                  (f"pitch {deg:+.1f} deg", (0, np.radians(deg)), (0, 0))]
    cases += [("yaw+pitch 1 deg", (np.radians(1), np.radians(1)), (0, 0)),
              ("shift y 2 mm", (0, 0), (2, 0)), ("shift z 2 mm", (0, 0), (0, 2)),
              ("1 deg + 2 mm both", (np.radians(1), np.radians(1)), (2, 2))]
    dists = (500.0, 1500.0, 3000.0)
    Pt = {d: targets(cal, d) for d in dists}
    print(f"{'laser moved by':20s} | {'aim error RMS / max in mm, no re-fit':^36s} | {'after step 3 (offsets only)':^36s} | offsets")
    print(f"{'':20s} | " + " ".join(f"{d / 1000:>4.1f} m     " for d in dists) + "| "
          + " ".join(f"{d / 1000:>4.1f} m     " for d in dists) + "| dV ch0, ch1")
    for label, tilt, shift in cases:
        true = gv.Calibration(cal.gain, cal.offset, cal.chan, gv.Galvo(tilt, shift, roll=cal.g.roll), cal.hyst)
        # step 3: spots of a few codes on the wall, then re-fit only the offsets in the CAD model
        V = np.array(STEP3_CODES, float)
        P = np.array([true.g.spot_on_plane(*true.angles(*v), wp, wn) for v in V])
        new = gv.refit_offset(cal, V, P)
        e0 = [aim_error(cal, true, Pt[d]) for d in dists]
        e1 = [aim_error(new, true, Pt[d]) for d in dists]
        dv = [new.offset[k] - cal.offset[k] for k in (0, 1)]
        dvch = [0.0, 0.0]
        for k in (0, 1):
            dvch[cal.chan[k]] = dv[k]
        print(f"{label:20s} | " + " ".join(f"{np.sqrt((e ** 2).mean()):5.1f}/{e.max():5.1f}" for e in e0) + " | "
              + " ".join(f"{np.sqrt((e ** 2).mean()):5.2f}/{e.max():5.2f}" for e in e1)
              + f" | {1e3 * dvch[0]:+6.0f} {1e3 * dvch[1]:+6.0f} mV")


if __name__ == "__main__":
    main()
