# Calibration: start here

This folder holds every calibration the tracker can load. Each subfolder is one complete calibration. The method behind it is in [docs/calibration.md](../docs/calibration.md); this page is the practical guide.

## Which calibration is in use

**`galvo-2026-12-15d-fast`** is `follow3d_dual.py`'s default since the night of 2026-12-15: the first calibration with **each camera's own lens model**, from the tablet board (`tools/calib/board_session.py`): `pi3b-2026-12-15/` for camera A (57 views, 0.16 px RMS, fx 961.3, centre (658.8, 395.2)) and `pi4b-2026-12-15/` for camera B (41 views, 0.16 px RMS, fx 957.7, centre (624.8, 424.8)); the bootstrap puts the corner distortion within ±0.6–1.3 px. Neither got all six views in the bottom-right corner (as the page shows it), but that corner is where they're least needed: the measured points reach 84–89 % of the corner radius. Board tilt: the low-tilt half and the high-tilt half of the views give focal lengths 5–8 px apart, more than noise alone explains, but the stereo fit, used as an independent check, prefers the high-tilt half and the all-views model equally (laser spots 0.42 / 0.46 px median off the epipolar line, low-tilt half 0.66) and moves the yaw by only ±0.1°: tilted views help, they don't bias. A 180°-rotated version of the lens models fits clearly worse (1.77 px), so the image orientation of the board views matches the trackers'. Stereo `stereo-2026-12-15-board/`: yaw −0.44° from the same tape (rail edge 568 mm from the robust plane of all 700 campaign spots; the yaw is now relative to the cameras' own optical centres, so it is not comparable to the Pi Zero lenses' 1.30°), pitch 1.59°, roll 1.77°, fitted to the same spot, dot and ball pairs as 15c: laser spots 0.46 px median off the epipolar line (Pi Zero lenses 0.88), 90 % within 1.25 px (3.46); towards the edges (350–500 px from camera A's centre) 1.0 px median (1.9). Ray gaps: spots 0.1–0.3 mm, ball 0.9–1.1 mm (1.5–1.7). The wall is flat to 1.1 mm RMS. Galvo fitted on top with `analyse_campaign.py`, which now drops spots far dimmer than the run's usual ones (`DIM_FRACTION`): at DAC ch0 = 9 V the beam leaves camera A's picture and a faint reflection (peak 40 against 255) was taken for the spot, 80 mm off, which bent the whole fit; this, not the lenses, was most of 15c's error. Held-out miss 6.6 mm RMS, 2.6 mm median (15c: 9.6 / 7.0); 1.9 mm RMS within 200 px of camera A's centre, 7.3 at 200–350 px, 10.7 beyond. With the Pi Zero lenses the same fixed fit gives 7.2 / 2.8, so the lenses improve the stereo, not the galvo. **The galvo itself limits it now:** passing over the same codes again, the horizontal mirror (M1, DAC ch1) lands up to ~20 px (~12 mm at 0.6 m) elsewhere, the same in both cameras, so the beam really moved: a slowly changing gain within one grid (its first pass, after a 2-minute pause, is the worst) and a sudden ~16 px shift in the middle of the `hyst` run. Wall-distance sources agree now: at the static spot (DAC 5/5) stereo 589 mm from camera A's lens, wall.json 587, galvo beam × camera A's ray 588, × camera B's ray 591; rail edge to wall.json 566 mm (tape 568). Earlier "beam × ray at the static spot: 20–30 mm off" was a fault in the check (it averaged three static positions), not the calibration.

**`galvo-2026-12-15c-fast`** was `follow3d_dual.py`'s default for a few hours in the evening of 2026-12-15: the rig now faces a wall 568 mm from the top front edge of the camera rail (taped, level; the rail edge is CAD (-82.5, 31, 10) under camera A, 22 mm below its lens and 1 mm in front). New laser campaign there (`recordings/calib-2026-12-15-fast`; its first grid run was mispaired, kept as `grid_mispaired`, and rerun). Stereo `stereo-2026-12-15-tape/`: yaw 1.30° set so that the rail edge lies 568 mm from the wall plane of the spots within 300 px of camera A's centre (±10 mm of tape = ∓0.25°; 12-10b's yaw from the 2.8 m wall was 1.52°, so the two distances agree), pitch 3.33° / roll 2.10° fitted to the campaign's 700 spot pairs, 4,300 timing_check.py dot pairs and 430 ball pairs: ray gaps 0.1–0.5 mm (spots), 1.6–1.7 mm (ball). Camera A's lens is 602 mm from the wall along its centre ray, and looks 18.7° off the wall's normal (the head's 15° tilt). Galvo fitted on top: held-out miss 4.3 mm RMS within 200 px of camera A's centre, 10.7 at 200–350 px, 15.5 beyond (16 mrad overall, 12-14: 3.1): the borrowed Pi Zero intrinsics are wrong at wide angles, and at 0.6 m the scan fills the picture (epipolar error 13.5 px RMS, mostly at the edges). wall.json: the plane of the central spots (4.7 mm RMS). Intrinsics per camera (step 1) are what is left.

**`galvo-2026-12-15-fast`** was `follow3d_dual.py`'s default for a few hours on 2026-12-15: `galvo-2026-12-14-fast` with the stereo's pitch/roll refitted from that day's data, because a camera had tilted ~2° since 12-14 (the cameras' rays missed each other by 18–21 mm, a constant ~38 px vertical offset, for the laser dot and the ball alike; after the refit 0.2 mm and 1.6 mm). Yaw, galvo and wall are 12-14's. Provisional like 12-14's; the board steps should replace it.

**`galvo-2026-12-14-fast`** was the default (since 2026-12-14; before: `galvo-2026-12-10b-fast`) of the trackers (`follow3d_dual.py`, `follow3d_crop.py`, `follow3d.py`), of `tools/track/sim_dual.py` and of `tools/detect/label.py` (option `--calib`). It replaced `galvo-2026-12-10-fast` the same evening: with the toggleable laser mounted the galvo's zero had moved by ~1 V, and camera B's yaw now comes from a measured distance (the CAD yaw put the wall at ~4.8 m instead of 2.8 m). See [Status 2026-12-10 (second calibration)](#status-2026-12-10-second-calibration).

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
| `galvo-2026-12-15d-fast/` | Stereo + galvo, **default of follow3d_dual.py** | Same wall and campaign as 15c, own lens models (`pi3b-2026-12-15/` = camera A, `pi4b-2026-12-15/` = camera B); stereo `stereo-2026-12-15-board/` (yaw −0.44°, pitch 1.59°, roll 1.77°, laser spots 0.46 px median off the epipolar line); galvo without the dim reflection spots: held-out 6.6 mm RMS, 2.6 mm median; wall.json robust over the grid spots (1.2 mm RMS) |
| `pi3b-2026-12-15/`, `pi4b-2026-12-15/` | Intrinsics of camera A (Pi 3B) and camera B (Pi 4B), tablet board | `board_session.py`, 57 / 41 views (42 saved, 1 rejected), 0.16 px RMS each |
| `galvo-2026-12-15c-fast/` | Stereo + galvo, default for a few hours on 2026-12-15 | Wall at 568 mm from the camera rail's top front edge (taped 2026-12-15). Campaign `recordings/calib-2026-12-15-fast`; stereo `stereo-2026-12-15-tape/` (yaw 1.30°, pitch 3.33°, roll 2.10°); galvo held-out 4.3 mm RMS near the centre, 10–16 mm towards the edges (borrowed intrinsics); wall.json from the central spots. `galvo-2026-12-15b-fast` (the same campaign with `--distance 568` taken as the lens' distance along the centre ray, yaw 2.43°) is wrong: the tape starts at the rail, not the lens |
| `galvo-2026-12-15-fast/` | Stereo + galvo, default for a few hours on 2026-12-15 | 12-14's galvo and wall; stereo pitch 1.26° → 3.33°, roll 2.15° → 2.02°, yaw kept (1.52°), fitted to 4,300 laser-dot pairs (timing_check.py) and 430 ball pairs (follow3d_dual runs 20:27 and 21:11) of 2026-12-15: ray gaps 20.7 → 0.2 mm (dot), 18.5 → 1.6 mm (ball). The dot came out at ~0.57 m: if the wall is still at 2.8 m, yaw (depth) is off too; check. Galvo check, same day (the dot at 5/5 V): the galvo beam meets camera A's ray at 0.33 m (14–26 mm apart) and camera B's at 0.67 m (61 mm apart), and wall.json puts the dot 30 px below where camera B saw it: the galvo model (offsets of 12-14; no start-up zero was saved on 12-15) doesn't fit the cameras either. In the 21:34 run 18 % of the aims asked for codes below the 0.5 V limit (down to −4.7 V) for aim points up to ±0.3 m sideways at 0.3–0.6 m. Recalibrate (laser campaign / board steps) before trusting depth or aim |
| `galvo-2026-12-14-fast/` | Stereo + galvo, default until 2026-12-15 (other trackers: still) | Same wall (~2.8 m). Laser campaign complete (all 8 runs), data `recordings/calib-2026-12-14-fast`. Stereo `stereo-2026-12-14-laser/`: pitch/roll refitted from the laser spots (+1.26° / +2.15°) with 12-10b's yaw kept (+1.52°, from the measured 2.8 m; the centre spot then comes out at 2.78 m), epipolar 1.57 px RMS, borrowed intrinsics. Galvo offsets 3.47 / 2.87 V (12-10b: 4.23 / 3.61), held-out miss 8.2 mm RMS (3.1 mrad). First tracker start with it: zero accepted, ray gaps 0.1–2.4 mm, 1.35 mrad after. Replace the stereo with the board steps when done |
| `galvo-2026-12-10b-fast/` | Stereo + galvo, default until 2026-12-14 | Wall at 2.8 m (measured, ±0.2 m), corner and sofa, a ball hanging in front at ~2.6 m. Stereo provisional, but yaw from the measured distance (`--distance 2800`). Toggleable laser (GPIO 26). Data `recordings/calib-2026-12-10b-fast` (not in git); results: [Status 2026-12-10 (second calibration)](#status-2026-12-10-second-calibration) |
| `galvo-2026-12-10-fast/` | Stereo + galvo, default for a few hours on 2026-12-10; superseded (old laser, CAD yaw: depths ~1.7x too far) | Wall and corner at ~2.1 m, sofa in front. Stereo provisional as below (pitch/roll from laser spots, the Pi Zero's intrinsics for both). Data `recordings/calib-2026-12-10-fast` (not in git); results: [Status 2026-12-10](#status-2026-12-10) |
| `galvo-2026-11-30-fast/` | Stereo + galvo, default until 2026-12-10; no longer fits the rig (camera B moved) | White wall at 0.53 m. Stereo provisional: pitch/roll from laser spots, both cameras use the Pi Zero's intrinsics. Report: [calibration-2026-11-30.md](../docs/test-reports/calibration-2026-11-30.md) |
| `galvo-2026-11-30/` | Stereo + galvo from the slow rig, before the stand was moved | Superseded, kept for comparison |
| `zero-2026-11-02/` | Intrinsics of the Pi Zero's camera (checkerboard) | Borrowed by **both** cameras until `galvo-2026-12-15d-fast` |

## Using a calibration

The tracker reads `calib/<name>/stereo.json` and `galvo.json` relative to the repo, so `calib/` must sit next to `tools/` on the Pi 4B (`~/llts/calib`).

```
rsync -az calib pi4:llts/                                   # copy calibrations to the Pi 4B
tools/track/start_tracking.sh --calib calib/<name>          # start tracking with a chosen calibration
```

To make a new calibration the default, change `--calib`'s default in `tools/track/follow3d_crop.py`, `tools/track/follow3d.py` and `tools/detect/label.py`, and update this page.

**Check that it fits:** at every start the tracker runs a galvo zero and prints `zero: ...` lines. Each spot should show a ray gap of a few mm (`gap 0.9 mm` is typical). `zero FAILED ... median ray gap 47 mm` means the calibration doesn't match the cameras.

**Start-of-run recalibration (dual tracker, since 2026-12-16).** `tools/track/start_dual.sh` (`follow3d_dual.py --startup recal`, the default) refits camera B's pitch and roll and the galvo's offsets and gains from a 7x7 laser grid at every start (~25 s with the galvo warm-up, ~15 s within 3 min of the last start; the whole start 28 / 18 s since 2026-12-17) and saves the result to `~/runs/recal_<time>/` on the Pi 4B. Check its `recal:` lines: `recal accepted`, epipolar median below 1 px, held-out codes a few mrad. It keeps the stored yaw (the wall distance can't be told from a turned camera without it): after the rig moved against the wall, pass a tape measurement, `--wall-mm 568` (top front edge of the front rail, level, to the wall). `recal REJECTED ... camera B turned by more than 2 deg`, or a stored calibration far off, means a full calibration (below) is due. Details: [docs/dual-rate-pipeline.md](../docs/dual-rate-pipeline.md#start-of-run-recalibration-2026-12-16).

## Making a new calibration (set up 2026-12-14)

Three data sets, in this order. Steps 1–2 need the tablet checkerboard, step 3 the laser. All commands run from the repo folder on the Mac. Each script stops the trackers' camera programs itself; start the tracker again afterwards (`start_dual.sh` restarts the sync pulse).

**Once on the Mac:** `python3 -m pip install -r tools/calib/requirements.txt scipy` (OpenCV is missing there as of 2026-12-14).

**1. Intrinsics (~10–15 min).** Both cameras at once: `python tools/calib/board_session.py` (Git Bash or PowerShell, repo folder). It starts both live views, captures both cameras in parallel while one person moves the tablet, shows both pictures and grids on one page (`http://<this pc>:8010`), ends each capture by itself (≥ 60 views, every cell ≥ 3, corners ≥ 6) and fits each camera into `calib/pi3b-<date>` / `calib/pi4b-<date>`. Rerun the same command to go on; `--corners 10` if a corner's distortion is over ±2 px. One camera at a time, as before: Tablet on `http://<pi>:8000/board`, guide for the person holding it: [tools/calib/README.md](../tools/calib/README.md) (≥ 70 cm, corners matter most, until the page says FERTIG, then Ctrl+C).
```
tools/calib/calibrate_pi.sh pi3 pi3b-<date>      # stereo camera A (Pi 3B, tracker's camera B / fastcam)
tools/calib/calibrate_pi.sh pi4 pi4b-<date>      # stereo camera B (Pi 4B, tracker's camera A / acam)
```
Good: RMS < 0.3 px, fx within a few % of 952.

**2. Stereo with the board (~5 min).** The board where **both** cameras see all of it, still for a moment per pose; vary distance (0.7–2.5 m), left/right, tilt. ~20 pairs.
```
tools/calib/stereo_calibrate.sh pi3b-<date> pi4b-<date> stereo-<date>
```
Fits camera B's pitch, yaw and roll with each camera's own intrinsics and the CAD baseline (`stereo_solve.py`), so no wall distance is needed any more. Writes `calib/stereo-<date>/stereo.json`. Good: reprojection RMS < 0.5 px per camera, angle sd < 0.05°. The fitted board square (mm) is a check: measure one square on the tablet; if it differs by more than ~2 %, the baseline isn't the CAD 165 mm.

**3. Laser campaign and galvo fit (~4 min, then a minute of fitting).** Head facing the wall at the working distance (2–3 m). The campaign now stops the sync pulse and the live views and switches the laser on and off itself (GPIO 26 on the Pi 4B). **Keep people out of the beam (about ±20°).**
```
python3 tools/stereo/campaign.py --deploy --shutter-full 4000
python3 tools/stereo/analyse_campaign.py recordings/calib-<date>-fast --stereo calib/stereo-<date>/stereo.json --save galvo-<date>-fast
```
With `--stereo` the laser spots only check the board's stereo (the epipolar error should be ~1–2 px) and the galvo is fitted on top; the board's `stereo.json` is copied unchanged. If a run's laser check fails, raise `--shutter-full` or lower it (saturated), and rerun the missing parts with `--only ...` as it prints. Without step 2, `--distance <mm>` (measured from camera A to the wall at its image centre) is the fallback.

**4. Use it.** `rsync -az calib pi4:llts/`, set `--calib`'s default in `tools/track/follow3d_dual.py` (and `follow3d_crop.py`, `tools/detect/label.py`, `tools/track/sim_dual.py`) to `calib/galvo-<date>-fast`, add a row to the table above, commit `calib/galvo-<date>-fast/` and the intrinsics folders. Then `tools/track/start_dual.sh`: the start-up zero should report ray gaps of a few mm.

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
