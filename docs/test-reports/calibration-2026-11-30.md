# Galvo calibration and variability, 2026-11-30

Rig: Pi 3B (camera A, left, reference) and Pi 4B (camera B, right, galvo DAC), head on the stand, white wall ~0.53 m away. Method: [calibration.md](../calibration.md), steps 2 and 3. Tools: `tools/stereo/` (fast rig: `campaign.py`, analysis: `analyse_campaign.py`). Data: `recordings/calib-2026-11-30-fast/` (not in git), result: `calib/galvo-2026-11-30-fast/`.

The laser had been taken out and put back, and the stand had been moved slightly, before this campaign. An earlier set of slow runs (`recordings/calib-2026-11-30/`, before the move) is used only for comparison.

## Summary
- **Steps 0 and 1 (checkerboard) were not possible here.** The board has to be ≥ 70 cm from the cameras (fixed focus), and the wall is at 53 cm. Both cameras therefore use the Pi Zero's intrinsics, and camera B's yaw stays at the CAD value. **Everything below is provisional until steps 0/1 are done with the head facing the room.**
- **Stereo, provisional:** camera B is pitched **−2.29°** and rolled **+0.47°** against the CAD, fitted from the epipolar error of the laser spots (it doesn't involve the galvo, so the doc's yaw/offset trade-off doesn't apply). The same values came out before the move (−2.26°, +0.47°), so the cameras didn't shift. About 1 px RMS of epipolar error remains, smooth across the image (0.25 px after removing a quadratic): camera B's real intrinsics differ from the borrowed ones.
- **Galvo, 7 numbers** (gain, offset and hysteresis per mirror, plus a roll):
  - 3.919 and 3.874 deg/V optical, so ±19.5° at ±5 V, not the ±30° the CAD assumes.
  - **DAC ch1 drives the lower (horizontal) mirror and ch0 the upper (vertical) mirror**, the opposite of what the scripts and `hardware-setup.md` assume.
  - Galvo roll **−1.18°** against camera A (before the move: −1.14°).
  - Offsets changed with the re-inserted laser: ch1 4.920 → 5.036 V, ch0 4.400 → 4.626 V, about 0.45° and 0.88° optical.
- **Aim check on 40 held-out codes visited in random order:**

| Model | Fit points (324) | Held-out (40) | Held-out at 3 m (scaled) |
|---|---|---|---|
| 4 numbers (gain + offset, as in the doc) | 3.52 mm | 3.10 mm | 15.5 mm |
| + galvo roll (5) | 1.81 mm | 2.05 mm | 10.2 mm |
| + hysteresis per mirror (7) | 1.55 mm | 1.45 mm | 7.2 mm |
| + 9-point linearity table per mirror | 1.06 mm | **1.02 mm** | **5.0 mm** |

  The doc's target ("a few mm at 2–3 m") is not reached yet. What's left grows toward the image edges like the epipolar error, so the stereo (intrinsics, yaw) is the most likely remaining limit.
- **Hysteresis is real and depends on the step size:**
  - The band grows from ~0.2 mrad optical (0.02 V steps) to 1.1–2.3 mrad (≥ 0.5 V steps). About ±1 mm at 0.5 m and ±3–6 mm at 3 m.
  - It explains the "drift" of the centre code seen in the slow runs.
  - Moving one mirror shifts the other by up to 0.5 mrad at (7, 7) (crosstalk).
- **The galvo is not linear in the code:** a repeatable wave of ±1.5–2.5 mrad optical per mirror over 1–9 V, the same in every row. The DAC/analog stage or the galvo drivers. A multimeter check of the DAC output at 1…9 V would tell which.
- **Dynamics:** a 4 V step (10 ms ramp at the current slew limit) has settled within 2 frames (8.7 ms at 230 fps) after the first motion; steps ≤ 2 V within one frame. **No overshoot** (< 1 %). Camera latency from move to frame: ~18–20 ms on both Pis.
- **Stability:**
  - Static noise 0.01–0.07 px.
  - Slow creep after a move of ≤ 1.3 px/min in camera A.
  - The grid repeated at the end of the campaign (~5 min later) moved by 0.1–0.2 px.
- **Step 3 (re-fit only the offsets) as written needs a far target:**
  - Five re-zero sequences gave the same offsets to 0.5 mV (0.03 mrad).
  - Model check with the measured calibration: when the 5 spots are on the 0.5 m wall, a 1° laser tilt leaves 4–5 mm at 3 m, and a 2 mm parallel beam shift becomes **8 mm at 3 m** (worse than no re-fit).
  - A single depth cannot tell an exit-point shift from an angle. Do step 3 on a surface at the working distance (2–3 m), or with spots at two depths and also fit the shift.

## Setup and timing
| | |
|---|---|
| Cameras | 1280x800 R8 raw (`rpicam-raw`) at 129.5 fps, 500 µs, gain 1; step response at 640x400, 230 fps |
| Detection | `spotd.c` on each Pi: median background, brightest 2x2, weighted centroid above 50 %, 32x32 patch stored per frame |
| Galvo | `galvod.py` on the Pi 4: whole plan, ≤ 0.1 V per DAC update, every move logged in CLOCK_MONOTONIC |
| Clock Pi 3 → Pi 4 | GPIO18 → GPIO17 edges with unique spacing before and after each run; offset −7.624 s, drift −12…+5 ppm |
| Frame times | rebuilt from the frame index (spots arrive in bursts through the pipe) |
| Campaign | 8 runs, 1312 galvo steps, 4.4 min including setup (the slow rig needed ~3 s per point) |

## Problems found and fixed
- **Galvo jump to the corner:** `move.py`/`galvod.py` kept the last DAC value in `/dev/shm`. systemd-logind deletes it ~10 s after the last SSH session ends. The next script assumed 0 V and jumped the galvo from the centre to the corner without a ramp. The state is now on disk (`tools/dac/galvo_state.py`), tagged with the boot id, and `galvod` writes nothing before its first move.
- **Sync wires** picked up 100 Hz mains noise until the ground between the Pis was connected; with GND all three wires (sync, both UART directions) are clean. Don't put a pull-up on the Pi 3's GPIO17: it fights the Pi 4's pull-downs and the idle line floats near the threshold.
- **The DAC was unplugged** at the start of the campaign: `galvod` stopped with an I2C error before the first move, and the galvo sat at the 0 V corner. Running the campaign again after replugging went through.
- Weak laser battery: the spot got too dim for the raw stream; with a charged laser it saturates even at 30 µs.

## Open
1. Steps 0 and 1 with the head facing the room (checkerboard at 0.7–3 m), then redo step 2. This is the biggest open error.
2. Decide how step 3 is done: far target, or two depths with offset + shift.
3. Measure the DAC output at 1…9 V to locate the non-linearity.
4. Swap the channel naming in the docs and scripts (ch0 = vertical), or swap the wires back.
5. UART: `enable_uart=1`, `dtoverlay=disable-bt`, console off (needs sudo).
