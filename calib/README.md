# Calibration: start here

This folder holds every calibration the tracker can load. Each subfolder is one complete calibration. The method behind it is in [docs/calibration.md](../docs/calibration.md); this page is the practical guide.

## Which calibration is in use

**`galvo-2026-11-30-fast`** is the default of the tracker (`follow3d_crop.py`, `follow3d.py`) and of `tools/detect/label.py` (option `--calib`).

> **Warning (2026-12-07): this calibration no longer fits the rig.** Camera B (Pi 4B) has tilted by about 3° relative to camera A since 2026-12-02, and its picture has become soft. The tracker's startup zero fails (laser spots miss the stereo calibration by ~47 mm at 1 m instead of < 5 mm), and camera B finds the ball in only ~3 % of frames. Redo the calibration (below) before trusting tracking results. Details: [Status 2026-12-07](#status-2026-12-07).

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
| `galvo-2026-11-30-fast/` | Stereo + galvo, **current default** | White wall at 0.53 m. Stereo provisional: pitch/roll from laser spots, both cameras use the Pi Zero's intrinsics. Report: [calibration-2026-11-30.md](../docs/test-reports/calibration-2026-11-30.md) |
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

Needs: both Pis on, laser on and charged, the head facing a surface both cameras see (a wall, best at the working distance of 2–3 m, with some depth variation such as floor and wall). The laser sweeps about ±20°: **keep people out of the beam.**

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
   python3 tools/stereo/analyse_campaign.py recordings/calib-<date>-fast --save galvo-<date>-fast
   ```
   Good result: epipolar error around 1 px RMS, held-out aim miss a few mm. The summary is written to `recordings/calib-<date>-fast/summary.txt`.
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
