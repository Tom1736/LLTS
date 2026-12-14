# Calibration: start here

This folder holds every calibration the tracker can load. Each subfolder is one complete calibration. The method behind it is in [docs/calibration.md](../docs/calibration.md); this page is the practical guide.

## Which calibration is in use

**`galvo-2026-12-10b-fast`** is the default of the trackers (`follow3d_dual.py`, `follow3d_crop.py`, `follow3d.py`), of `tools/track/sim_dual.py` and of `tools/detect/label.py` (option `--calib`). It replaced `galvo-2026-12-10-fast` the same evening: with the toggleable laser mounted the galvo's zero had moved by ~1 V, and camera B's yaw now comes from a measured distance (the CAD yaw put the wall at ~4.8 m instead of 2.8 m). See [Status 2026-12-10 (second calibration)](#status-2026-12-10-second-calibration).

Note: the Pi 4B's own copy of `follow3d_crop.py` has local changes (a jump guard) and was not replaced, so it still defaults to the old calibration there; pass `--calib calib/galvo-2026-12-10b-fast`.

## What is in a calibration folder

| File | Contents | Made by |
|---|---|---|
| `stereo.json` | Camera B's rotation against camera A (pitch, roll, yaw in degrees) and which intrinsics each camera uses (`cal_A`, `cal_B`) | `tools/stereo/analyse_campaign.py --save` |
| `galvo.json` | Galvo model: gain, offset and hysteresis per mirror, galvo roll, which DAC channel drives which mirror | same |
| `wall.json` | The wall plane the laser hit during calibration (camera A frame, mm). Only for reference | same |
| `galvo_table.json`, `galvo_with_table.json` | Optional 9-point linearity table per mirror (only in `galvo-2026-11-30-fast`) | analysis of 2026-11-30 |
| `calibration.json` + `img_*.jpg` | One camera's intrinsics (focal length, centre, distortion) and the checkerboard images they came from | `tools/calib/calibrate_pi.sh` |

| Folder | What | Notes |
|---|---|---|
| `galvo-2026-12-10b-fast/` | Stereo + galvo, **current default** | Wall at 2.8 m (measured, ±0.2 m), corner and sofa, a ball hanging in front at ~2.6 m. Stereo provisional, but yaw from the measured distance (`--distance 2800`). Toggleable laser (GPIO 26). Data `recordings/calib-2026-12-10b-fast` (not in git); results: [Status 2026-12-10 (second calibration)](#status-2026-12-10-second-calibration) |
| `galvo-2026-12-10-fast/` | Stereo + galvo, default for a few hours on 2026-12-10; superseded (old laser, CAD yaw: depths ~1.7x too far) | Wall and corner at ~2.1 m, sofa in front. Stereo provisional as below (pitch/roll from laser spots, the Pi Zero's intrinsics for both). Data `recordings/calib-2026-12-10-fast` (not in git); results: [Status 2026-12-10](#status-2026-12-10) |
| `galvo-2026-11-30-fast/` | Stereo + galvo, default until 2026-12-10; no longer fits the rig (camera B moved) | White wall at 0.53 m. Stereo provisional: pitch/roll from laser spots, both cameras use the Pi Zero's intrinsics. Report: [calibration-2026-11-30.md](../docs/test-reports/calibration-2026-11-30.md) |
| `galvo-2026-11-30/` | Stereo + galvo from the slow rig, before the stand was moved | Superseded, kept for comparison |
| `zero-2026-11-02/` | Intrinsics of the Pi Zero's camera (checkerboard) | Borrowed by **both** cameras until each has its own (step 0) |

## Using a calibration

The tracker reads `calib/<name>/stereo.json` and `galvo.json` relative to the repo, so `calib/` must sit next to `tools/` on the Pi 4B (`~/llts/calib`).

```
rsync -az calib pi4:llts/                                   # copy calibrations to the Pi 4B
tools/track/start_tracking.sh --calib calib/<name>          # start tracking with a chosen calibration
```

To make a new calibration the default, change `--calib`'s default in `tools/track/follow3d_crop.py`, `tools/track/follow3d.py` and `tools/detect/label.py`, and update this page.

**Check that it fits:** at every start the tracker runs a galvo zero and prints `zero: ...` lines. Each spot should show a ray gap of a few mm (`gap 0.9 mm` is typical). `zero FAILED ... median ray gap 47 mm` means the calibration doesn't match the cameras.

## Making a new calibration (about 10 minutes)

Needs: both Pis on, laser on (the toggleable laser: `ssh pi4 'pinctrl set 26 op dh'` before, `... op dl` after) and charged, the head facing a surface both cameras see (a wall, best at the working distance of 2–3 m, with some depth variation such as floor and wall). The laser sweeps about ±20°: **keep people out of the beam.**

1. **Free the sync pin.** The calibration rig uses GPIO18 for its own clock bursts, which the tracker's 10 Hz pulse occupies:
   ```
   ssh pi4 'sudo ~/llts/tools/sync/pulse.sh stop'
   ```
2. **Run the laser campaign** (about 4 minutes; builds the helper programs on both Pis the first time):
   ```
   python3 tools/stereo/campaign.py --deploy --shutter-full 4000
   ```
   Data goes to `recordings/calib-<date>-fast/` (not in git). A laser check runs before each part and stops the campaign if a camera's spot is too dim; then raise `--shutter-full` or charge the laser, and rerun the missing parts with `--only holdout,hyst,settle,static,step3,range,grid2`.
3. **Fit and save:**
   ```
   python3 tools/stereo/analyse_campaign.py recordings/calib-<date>-fast --distance <mm> --save galvo-<date>-fast
   ```
   `--distance`: the measured distance from camera A (the Pi 3B's camera) to the wall at the middle of its view, in mm. Camera B's yaw is set so the laser spots there are that far away. Without it the yaw is the CAD value, which put the wall ~1.7x too far on 2026-12-10 (the epipolar error barely depends on yaw, and the galvo fit absorbs any depth scale). Good result: epipolar error 1–3 px RMS, held-out aim miss a few mm. The summary is written to `recordings/calib-<date>-fast/summary.txt`.
4. **Use it:** copy to the Pi 4B and start the tracker with `--calib calib/galvo-<date>-fast` (see above); `start_tracking.sh` restarts the sync pulse.
5. Add a line for the new folder to the table above and commit `calib/galvo-<date>-fast/`.

**Intrinsics (step 0, optional but the largest open error):** with the tablet checkerboard at ≥ 70 cm, `tools/calib/calibrate_pi.sh <pi-ip> <name>` writes `calib/<name>/calibration.json` (guide: [tools/calib/README.md](../tools/calib/README.md)). Note: `analyse_campaign.py` currently always uses `zero-2026-11-02` for both cameras; using per-camera intrinsics needs a small change there (`st.Stereo(cal_A=..., cal_B=...)`).

## Looking at both cameras

To compare the two cameras live (alignment, sharpness, tilt), one command from the repo folder on the Mac:

```
tools/calib/compare.sh          # starts the live view on both Pis, checks frames, opens the page (~8 s)
tools/calib/compare.sh stop     # frees the cameras again; do this before tracking
```

It opens [tools/calib/dual.html](../tools/calib/dual.html). Views: side by side with a guide line at the same row, overlay (A red, B cyan), blink, sharpness per camera.

**Focusing a lens: "Fokus-Helfer".** Press the button, choose the camera you are turning (the other one is the reference), then: turn a little (about 1/8 turn), let go, wait 1–2 s. The page tells you whether the picture got sharper or blurrier than before that turn ("✓ Schärfer: weiter so", "✗ Unschärfer: andersherum drehen", "✗ Über das Optimum hinaus: ein Stück zurück", "✓ So scharf wie die Vergleichskamera: fertig"). It measures the edge blur in px (width of edges from the gradient at three scales), which does not depend on brightness, contrast or what is in the picture; it skips frames while the turned camera moves, and frames where the reference camera's value jumps (the scene itself changed, e.g. someone stepped close). A chart shows both values over the last 3 minutes. It needs some edges in view of both cameras (a shelf, a door frame, a poster); keep your hand out of the picture while it measures. Starting it stops a running tracker, since both can't use the cameras at once. If the picture freezes ("Bild steht" on the page, `dmesg` shows `stream on failed`), reboot that Pi and run the command again.

## Status 2026-12-07

Found while tracking was "much worse than three days ago with the same software":

- **Not the software:** the tracker code is unchanged since 2026-12-02, and both Pis deliver identical raw camera data (mode, format, stride). The Pi 4B was reinstalled on 2026-12-05 and set up again with [tools/setup/pi_setup.sh](../tools/setup/pi_setup.sh) ([hardware-setup.md](../docs/hardware-setup.md)).
- **Camera B tilted:** a fixed landmark (a box on the wall by the door, same room) moved by dx −31, dy −12 px in camera A but dx −34, **dy +44 px** in camera B (1280x800) between 2026-12-02 22:16 and 2026-12-07. The rig turned a little as a whole; camera B alone tilted about 3°. The camera ribbons have no strain relief yet ([head mount README](../cad/head-mount/README.md)), so a pulled ribbon (Pi 4B reflash, rewiring) is the likely cause.
- **Camera B soft:** the laser spot in raw frames has an RMS radius of 6.0 px in camera B vs 3.4 px in camera A (on 2026-11-30 both 4.3 px), and a third of the brightness. The cameras are DFRobot SEN0634 (OV9281, 2.85 mm, fixed focus; the lens is not meant to be turned), so check the lens for a smudge.
- **Partial laser run:** `recordings/calib-2026-12-07-fast` (grid only, on the author's machine) stopped at the holdout part because camera B's spot was too dim. Its fit was poor (6.8 px epipolar RMS), so nothing was saved here.
- **Next:** clean camera B's lens, add strain relief to its ribbon, then make a new calibration as above.

## Status 2026-12-10

New calibration `galvo-2026-12-10-fast`, made from Windows (`campaign.py` with ssh aliases `pi3` / `pi4` for `tom@192.168.1.94` / `.88`, then `analyse_campaign.py --save`). The head faced the wall and corner at ~2.1 m with the sofa in front.
- **Before it could run:** the sync wire to the Pi 3B (Pi 4B pin 11 ↔ Pi 3B pin 11) was off: the Pi 3B's GPIO17 only followed its own pull. It also needs the galvo centred: after a reboot the DAC is at 0 V and the spot is outside both views (`galvo_move.py --from 0 0 5 5`).
- **Laser:** spot in 100 % of frames in both cameras at the default 2 ms (saturated, peak 255); 4 ms (`--shutter-full 4000`, suggested above for the dim camera B) now fails the check in camera A. Camera B's spot is as bright as camera A's again.
- **Stereo:** camera B pitch +1.97°, roll +1.61° (2026-11-30: −2.29°, +0.47°: it has moved); epipolar error 1.23 px RMS (max 3.5), 0.31 px after a smooth fit; rays meet within 4.0 mm on average.
- **Galvo:** gains 3.51 / 3.90 °/V optical (ch1 lower mirror, ch0 upper), offsets 5.037 / 5.412 V, roll +2.38°. Aim miss on 40 held-out codes: 17.4 mm RMS with gain + offset + roll, 20.3 mm with hysteresis added, at ~2.1 m (4.1 / 4.8 mrad; 2026-11-30: 1.5–2 mm at 0.53 m, ~3 mrad). The horizontal mirror is the weaker one: residual 2.8 mrad against 0.9, hysteresis half band 2.7 mrad (44 mV of code), and a fit on one approach direction misses the opposite one by 42–55 mm.
- **Camera B is not steady:** a still spot moves 0.2–0.9 px RMS in camera B (0.07–0.3 px in camera A) and creeps 2–3.5 px/min (2026-11-30: 0.01–0.07 px, ≤ 1.3 px/min). Check its mount and ribbon.
- **Dynamics** as on 2026-11-30: no overshoot, ≤ 2 V steps settled within a frame at 230 fps, 4 V within two; camera latency 18–25 ms in the full mode.
- **Not reached at DAC 0 V on X** (range run): the spot is outside both views there.
- The fit wrote Windows paths into `stereo.json` (fixed by hand here; `analyse_campaign.py` now always writes `/`).

## Status 2026-12-10 (second calibration)

`galvo-2026-12-10b-fast`, after the toggleable laser was mounted. The laser was switched on for the campaign with `pinctrl set 26 op dh` on the Pi 4B and the sync pulse stopped (`pulse.sh stop`). Measured distance to the wall 2.8 ± 0.2 m; the scene is only partly wall, at an angle, with the corner and the sofa: fine for the fit, which uses the triangulated spots themselves (the `wall.json` plane fit is not meaningful here and is not used by the trackers).
- **Campaign:** grid, holdout, hyst, settle, static and step3 complete; it stopped at the range run (at the field's extreme codes the spot leaves camera A's view: the laser check failed with 87 %), so range and grid2 (drift) are missing. Of the 9x9 grid, 300 of 648 steps had the spot in both cameras at this distance.
- **Stereo:** with the CAD yaw the spot nearest camera A's centre triangulated to 5.09 m. With `--distance 2800`: camera B yaw +1.52° (+1.78° at 2.6 m, +1.29° at 3.0 m), pitch +1.49°, roll +2.04° (earlier the same day +1.97° / +1.61°: camera B moved again). Epipolar error 2.79 px RMS (one outlier at the edge of the view, 32 px; otherwise ≤ 3.5 px), rays meet within 2.9 mm on average. The hanging ball triangulates to 2.62 m (gap 0.2–0.3 mm) in front of the 2.8 m wall.
- **Galvo:** offsets 4.230 / 3.612 V (was 5.04 / 5.41: the laser mount moved the zero), gains 3.76 / 3.88 °/V optical, roll +2.53°. Held-out aim miss 7.6 mm RMS (2.9 mrad) with hysteresis, 8.9 mm (3.3 mrad) without. The tracker's start-up zero moved the offsets by a further 0.07 / 0.03 V.
- **Check with the tracker:** with the galvo at the codes the tracker sent for the hanging ball and the laser on, both cameras show the laser dot in the middle of the ball.
- **Camera B still creeps:** 1.2–2.8 px/min in the static runs.
