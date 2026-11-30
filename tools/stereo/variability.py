"""Repeatability of the galvo + cameras, from rig.py runs and a saved calibration.

- hysteresis: rows tagged hyst_<x>_<y>, the same code reached from 8 directions (the row before
  each one, tagged "via", is where it came from)
- drift: rows tagged "centre" in all given runs, against time
- fit stability: the galvo fit repeated on each run's grid, and each fit checked on the other run

usage: python3 variability.py calib/<name> <run_dir> [<run_dir> ...]
"""
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import galvo as gv  # noqa: E402
import rig  # noqa: E402
import stereo as st  # noqa: E402
from calib_galvo import arrays  # noqa: E402


def main():
    name, runs = sys.argv[1], sys.argv[2:]
    S = st.Stereo.from_json(os.path.join(st.ROOT, name, "stereo.json"))
    allrows = {r: rig.load(r) for r in runs}

    # ---- hysteresis ----
    for run, rows in allrows.items():
        groups = defaultdict(list)
        for i, r in enumerate(rows):
            if r["tag"].startswith("hyst_") and not np.isnan(r["uA"]) and i > 0:
                prev = rows[i - 1]
                P, _ = S.triangulate(r["uA"], r["vA"], r["uB"], r["vB"])
                groups[r["tag"]].append((prev["dac_x"] - r["dac_x"], prev["dac_y"] - r["dac_y"], P[0] if P.ndim > 1 else P,
                                         r["uA"], r["vA"]))
        for tag, g in groups.items():
            P = np.array([x[2] for x in g])
            uv = np.array([[x[3], x[4]] for x in g])
            m = P.mean(0)
            print(f"{os.path.basename(run)} {tag}: {len(g)} approaches, 3D spread max {np.linalg.norm(P - m, axis=1).max():.2f} mm, "
                  f"image A spread u {np.ptp(uv[:, 0]):.2f} px, v {np.ptp(uv[:, 1]):.2f} px")
            for dx, dy, p, u, v in g:
                d = p - m
                print(f"   from dV ({dx:+.2f},{dy:+.2f}): offset {d.round(2)} mm, uA {u:7.2f} vA {v:7.2f}")

    # ---- drift on the centre code ----
    cen = []
    for run, rows in allrows.items():
        for i, r in enumerate(rows):
            if r["tag"] == "centre" and not np.isnan(r["uA"]):
                P, _ = S.triangulate(r["uA"], r["vA"], r["uB"], r["vB"])
                prev = rows[i - 1] if i else r
                cen.append((r["t"], P, prev["dac_x"] - 5, prev["dac_y"] - 5))
    if cen:
        cen.sort(key=lambda c: c[0])
        t0 = cen[0][0]
        print(f"\ncentre code, {len(cen)} visits over {(cen[-1][0] - t0) / 60:.1f} min:")
        P = np.array([c[1] for c in cen])
        for t, p, dx, dy in cen:
            print(f"   t={(t - t0) / 60:5.1f} min  came from dV ({dx:+.2f},{dy:+.2f})  {(p - P.mean(0)).round(2)} mm")

    # ---- fit stability across runs ----
    fits = {}
    for run, rows in allrows.items():
        Vg, uvg, _ = arrays(rows, "grid")
        if len(Vg) < 20:
            continue
        Pg, _ = S.triangulate(*uvg.T)
        cal, _ = gv.fit(Vg, Pg)
        fits[run] = (cal, Vg, Pg)
        print(f"\nfit on {os.path.basename(run)}: gain M1 {np.degrees(cal.gain[0]):+.4f} M2 {np.degrees(cal.gain[1]):+.4f} deg/V, "
              f"offset M1 {cal.offset[0]:.4f} M2 {cal.offset[1]:.4f} V")
    for r1, (cal, _, _) in fits.items():
        for r2, (_, V2, P2) in fits.items():
            if r1 != r2:
                miss = np.array([cal.miss_mm(*v, p) for v, p in zip(V2, P2)])
                print(f"  fit {os.path.basename(r1)} checked on {os.path.basename(r2)}: miss RMS {np.sqrt((miss ** 2).mean()):.2f} mm, max {miss.max():.2f}")


if __name__ == "__main__":
    main()
