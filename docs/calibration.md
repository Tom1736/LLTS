# Calibration: beforehand and in real time

How the cameras, the stereo pair and the galvo are calibrated before a run, and which parts keep themselves up to date while the system runs.

**Status (2026-11-30):** camera intrinsics run ([`tools/calib/`](../tools/calib/README.md)). Galvo step 2 runs with the fast rig in [`tools/stereo/`](../tools/stereo/) (`campaign.py`, `analyse_campaign.py`); results and findings: [calibration-2026-11-30.md](test-reports/calibration-2026-11-30.md). Stereo step 1 is still provisional (pitch/roll from laser spots, borrowed intrinsics). The laser startup routine below replaces step 3; it is designed, not built.

## Principle: positions from the CAD, angles from measurement
- **Position errors stay small.** A part that sits 1 mm off moves the result by about 1 mm, even at 3 m. The printed head places everything to within about a millimetre, so positions come from the CAD and are never fitted.
- **Angle errors grow with distance.** 1° is about 50 mm at 3 m, more than a ball's width (40 mm). Angles are what gets measured.
- **No two fitted numbers may describe the same error.** If two numbers can explain the same miss, a fit trades them against each other and gets worse, not better. Every number below covers a group of physical causes that all look the same, and nothing else covers that group.

Handy numbers (OV9281, fx ≈ 952 px):

| | Value |
|---|---|
| 1 px | ≈ 1.05 mrad ≈ 0.06° |
| 1° | ≈ 17 px |
| Disparity of the ball at 3 m (165 mm baseline) | ≈ 52 px |
| Depth change per 1 px of disparity | ≈ 25 mm at 2 m, ≈ 57 mm at 3 m |

The last row is why the stereo rotation has to be right to a few tenths of a pixel (about 0.02°). A camera that is 1° off and not calibrated gives depths that are wrong by about 30 % at 3 m.

## What is calibrated

All angles are expressed in camera A's frame (camera A = the one on the Pi 3B). Camera A is the reference, so it has no pose of its own to fit.

| Number | Count | Fitted from | When | In real time |
|---|---|---|---|---|
| Camera intrinsics (per camera) | - | tablet checkerboard, one camera at a time | once per camera, after focus is locked | no |
| Camera B rotation: pitch, roll | 2 | checkerboard seen by both cameras | once after mounting | **yes**, from the epipolar error |
| Camera B rotation: yaw | 1 | the same checkerboard views | once after mounting | **watched only** |
| Galvo zero offset X/Y | 2 | laser spots on the room, triangulated | once, then again after the laser moves | **yes**, from the laser miss |
| Galvo gain X/Y | 2 | the same laser spots | once | no, electronics don't vibrate |

That is 7 fitted numbers, in three separate fits that each have their own data.

**Fixed from the CAD** ([`llts_head.scad`](../cad/head-mount/llts_head.scad)):
- **Stereo baseline:** 165 mm lens to lens (`cam_spacing`). A 1 mm error is a 0.6 % depth scale error.
- **Galvo position relative to camera A:** centred between the cameras, 30 mm behind the camera fronts, beam height 31.5 mm against lens height 32 mm. Turn it into camera A's frame with the toe-in (`toe_in`, 3.3°).
- **Mirror spacing:** the gap between the lower (X) and upper (Y) mirror. The CAD uses 17.5 and 28 mm above the bracket bottom, so about 10.5 mm; measure it with calipers once.

**Which causes each fitted number covers:**

| Causes that look the same | Covered by | Why that's fine |
|---|---|---|
| Laser tilted in its clips, galvo turned in its seat, camera A turned in the head, zero error of the analog stage | galvo zero offset X/Y | All shift the beam by a constant angle. Only their sum matters for aiming, and the sum is what gets measured. |
| DAC scale, gain of the ±5 V stage, galvo driver gain | galvo gain X/Y | All scale the angle the same way. |
| Camera B turned, its image centre (cx/cy) slightly off | camera B rotation | The image centre stays fixed from the intrinsics. The rotation absorbs the rest, and the rays come out the same. |

## Before calibrating: mechanics
Do these first. Everything after them assumes nothing moves any more.

1. **Lock the focus.** Set focus with the live view, then put a drop of glue on the lens thread. A lens that turns, even from vibration, invalidates the intrinsics, and no online correction can recover that.
2. **Mount the cameras in the head** and give the ribbon cables strain relief, so they can't pull the cameras in their press fits (see the open points in the [CAD README](../cad/head-mount/README.md#open-points)).
3. **Align the laser roughly,** as in [Aligning the laser](../cad/head-mount/README.md#aligning-the-laser). The goal is only that the spot sits near the centre of the lower mirror, so it never walks off a mirror at full scan. Software takes care of where the beam points.
4. **Glue the laser sliders** (a drop between blade and socket). It doesn't need to be exact, only to stay put.

## Before a run: offline calibration

### Step 0: camera intrinsics
Per camera, with the existing tools: [`tools/calib/README.md`](../tools/calib/README.md). Target: RMS reprojection error < 0.3 px, measurements reaching > 90 % of the corner radius.

- **Use raw sensor images.** The cameras are mounted upside down. If the image is ever flipped in software, the intrinsics change with it: cx' = 1279 − cx, cy' = 799 − cy. Simplest is never to flip.

### Step 1: stereo rotation (3 numbers)
1. Show the tablet checkerboard to **both** cameras. A view counts only when both Pis see the whole board in the same still moment (the same "hold still, flash green" capture as for the intrinsics).
2. Take about 20–30 views at 0.7–3 m, tilted, covering the overlap of both fields of view. Include far views, because that is where the ball will be.
3. Solve with the intrinsics of both cameras held fixed and the baseline held at the CAD value. Fit only camera B's 3 rotation angles.
4. **Check:**
   - **Epipolar error:** a corner seen by camera A lies on a line in camera B's image. Its distance from that line should be < 0.3 px.
   - **Known length:** triangulate the board at 2–3 m and compare the corner spacing with the real square size.

Use only the checkerboard here. Laser spots must not be used for the stereo fit: they also feed the galvo fit, and a camera B yaw and a galvo X offset produce the same error there.

### Step 2: galvo (4 numbers)
1. Laser at the lowest power, laser safety glasses, short exposure.
2. Step through a grid of about 5×5 to 7×7 DAC codes, spread evenly around the centre, and aim at the room: walls, floor, a box. Different depths are fine and even welcome; no target is needed.
3. For each code, find the spot in both cameras and triangulate it with step 1.
4. From the CAD galvo position and mirror spacing, compute for each spot the two mirror angles that would hit it (two-mirror model; the optical angle is twice the mirror angle).
5. Fit per axis a straight line: mirror angle = gain × (code − offset). That gives gain and offset for X and Y.
6. **Check:** aim at a few spots that were not used in the fit. The laser should hit them within a few mm at 2–3 m.

If the check fails and the leftover error has a clear pattern, add exactly one number for that pattern, nothing in advance. Example: the error grows toward the corners in a rotating pattern → add a galvo roll.

### Step 3: laser moved (2 numbers)
After the laser was touched, or at every start:
1. Fire 3–5 known codes, find and triangulate the spots.
2. Re-fit only the galvo zero offset X/Y. Everything else stays.

This works because a tilt of the incoming laser shifts the whole scan pattern almost exactly like a galvo zero offset. A parallel shift of the laser only shifts the beam by the same few mm and doesn't matter for aiming.

For scale: the clips are 67 mm apart, so moving the back slider 1 mm tilts the beam by about 0.86°, about 45 mm at 3 m.

### Validity
| Event | Redo |
|---|---|
| Lens focus turned | step 0 for that camera, then steps 1–2 |
| Camera pressed back in, or cable pulled | step 1, then step 2 |
| Galvo reseated | step 2 |
| Laser touched, glue broken | step 3 |
| Galvo, DAC or analog stage swapped | step 2 |
| Every start | step 3 (automatic, a few seconds) |

## While running: real-time updates

Vibration can make parts drift a little. Four of the seven numbers can follow that drift from data the system produces anyway:

| Number | Signal | Update |
|---|---|---|
| Galvo zero offset X/Y | where the laser spot lands relative to the ball, in camera A | yes |
| Camera B pitch, roll | epipolar error of every matched ball detection | yes |
| Camera B yaw | not visible in the epipolar error | watch only |
| Galvo gain X/Y | none needed | no |

### Galvo offset from the laser miss
The miss between laser spot and ball is exactly what the system is trying to make zero, so it's the most direct signal. Correct it through the galvo zero offset, slowly.

**Seeing the spot without confusing the tracker.** A spot that misses lands on the background next to the ball, and the tracker could take it for the ball. So gate the laser with the exposure:
- **Most frames:** exposed with the laser off. These are used for tracking.
- **Every Nth frame** (e.g. every 10th): exposed with the laser on. Only these are used to measure the miss, and they are not used for tracking.
- **Between exposures:** the laser is on. Exposures are short, so the laser stays on most of the time.
- This uses the laser enable line that is already in the [architecture](system-architecture.md).

### Camera B pitch and roll from the epipolar error
- Every frame with the ball in both cameras gives one epipolar error: how far the ball in camera B lies from the line that camera A's detection allows. Hundreds per second, for free.
- The cameras are synced to within 8 µs, so even a fast ball (0.16 mm of movement at 20 m/s) is good enough for this.
- A persistent error perpendicular to the epipolar lines means camera B's pitch or roll has moved.

### Camera B yaw: watch only
A yaw of camera B slides points **along** their epipolar lines, so the epipolar error can't see it. It changes the disparity, so it changes depth. Watch it with an independent depth:
- **Ball size:** the apparent size of the 40 mm ball, averaged over many frames.
- **Gravity:** a wrong depth scale makes the measured vertical acceleration of a falling ball wrong, most clearly near the top of a throw where drag is small.

If either check drifts, redo step 1 with the checkerboard. Don't fit yaw online from laser spots: there a camera B yaw and a galvo X offset produce the same error.

The aim is forgiving of yaw: the galvo sits midway between the cameras, so a depth error mostly moves the point along the galvo's own line of sight. The offset loop absorbs what's left. Mostly the velocity estimate and the predictor's timing suffer.

### Rules for every online update
- **Slow:** time constants of seconds (offset) to tens of seconds (stereo angles), not frames. Single detections are noisy; only drift needs following.
- **Clamped:** allow only a small range around the offline values, e.g. ±0.5°. A bad stretch of data can then never pull the calibration away.
- **Trusted data only:** confident tracks, both cameras, outliers removed.
- **Jumps are flagged, not chased:** a press fit that slips shows up as a sudden jump in the epipolar error or the miss, not a drift. Raise a flag and redo the matching offline step instead of letting the slow loop wander after it.
- **Log** the online values with the run, so drift can be seen afterwards.

## Pitfalls
- **Crop windows use their own coordinates.** Add the window's origin to every centroid before undistorting, otherwise a moved window looks like a moved ball.
- **Separate windows per camera.** A 1° pitch or roll difference puts the ball about 17 px higher in one image than the other, which matters for a 64-row window. Project the predicted 3D point into each camera separately; don't use the same rows for both.
- **Don't rectify.** Rectifying toed-in cameras costs field of view, and only one point per frame is triangulated. Undistort the two centroids and triangulate directly.
- **One reference frame.** Everything is in camera A's frame. Don't mix in the head's frame or the CAD pitch of 15°; the calibration absorbs them.

## Measured 2026-11-30: what changes in this plan
Details and numbers: [calibration-2026-11-30.md](test-reports/calibration-2026-11-30.md).

- **The galvo needs more than 4 numbers.** Per mirror: gain, offset, a hysteresis half-band (±1–2 mrad optical, grows with the step size) and a 9-point linearity table (a repeatable ±2 mrad wave over the code range). Plus one galvo roll (−1.18°). Held-out aim error at 0.5 m: 3.1 mm with 4 numbers, 1.0 mm with all of them.
- **Channels:** DAC ch1 drives the lower (horizontal) mirror, ch0 the upper (vertical) one. The fit finds this from the data.
- **Steps 0/1 need room:** the board must be ≥ 70 cm away. Point the head into the room for them; the wall at ~0.5 m is too close.
- **Step 3 as written fails at a single short distance.** Spots on one plane can't separate a parallel shift of the beam from an angle; a 2 mm shift re-fitted at 0.5 m becomes an 8 mm aim error at 3 m. Replaced by the startup routine below.
- **Repeatability is good:** spot noise 0.01–0.07 px, mirrors settled within 2 frames at 230 fps without overshoot, drift 0.1–0.2 px over 5 min. The fast campaign (8 runs, ~1300 galvo steps) takes 4.4 min.

## Laser startup routine (replaces step 3)
Goal: after the laser was taken out and put back, get its pose in under a second at every start, without a target, then keep it right while running.

**What changes when the laser is re-inserted:** the incoming beam's direction (2 angles) and position (2 shifts, ±3 mm slider range). Everything else (galvo gains, hysteresis, table, roll, camera poses) stays from the offline calibration.

**Startup (active, < 0.5 s):**
1. Fire 6–9 codes spread over the field, each reached from the same direction (pre-point 0.5 V below, so the hysteresis state is known). At 130 fps and ~50 ms per code that is ~0.4 s.
2. Triangulate each spot. The spots must lie at **two or more depths**, or on a surface that is clearly tilted, otherwise shift and angle can't be told apart (see above). In the room this is normally given (wall + floor/table, or the ball's background); on a single flat wall close by, fit only the 2 angles and keep the shifts from the last good value.
3. Fit 4 numbers: laser yaw, pitch, shift y, shift z, with the galvo model's incoming beam (the two-mirror model in `tools/stereo/galvo.py` already takes `laser_tilt` and `laser_shift`). Check: residual per spot < ~1 mrad, otherwise reject and keep the old values.

**Running (passive):** the laser-on frames that the doc already plans for the miss measurement (every Nth frame) give the spot next to the ball. Feed the miss into the same 4 numbers slowly (seconds), clamped, as in the rules above. This also follows creep and the hysteresis state the static model can't predict.

**Why this is worth it:** a 1° laser tilt is ~50 mm at 3 m; the routine takes it to the level of the galvo model (~1–2 mrad). Without re-fitting the shift, a 2 mm shift alone stays a ~2 mm error at all distances, which is acceptable; mis-fitting it as an angle is not.

## Latency map (move → measurement), measured 2026-11-30
From the fast rig's logs (galvo move times and frame times on the Pi 4's clock, Pi 3 mapped over the sync wire). The measured "move start → first frame showing the jump" was **18–20 ms** at 1280x800 / 130 fps and **11–14 ms** at 640x400 / 230 fps.

| Piece | 1280x800 @ 130 fps | 640x400 @ 230 fps | ROI 320x128 @ 678 fps (crop eval.) |
|---|---|---|---|
| DAC ramp to target (0.1 V/update, ~0.45 V/ms) | 1–10 ms (step size) | same | same |
| Mirror settling after the ramp | ≤ 1 frame, no overshoot | ≤ 1 frame | – |
| Wait for the next exposure (half a frame on average) | 3.9 ms | 2.2 ms | 0.7 ms |
| Exposure (500 µs, the middle counts) | 0.25 ms | 0.25 ms | 0.25 ms |
| Readout | 6.4 ms (800 rows) | 3.2 ms | 1.0 ms |
| `rpicam-raw` → pipe → `spotd` (buffering, bursts) | ~5–8 ms (rest of the measured total) | ~4–6 ms | 0.26 ms DQBUF + 0.4 ms copy/detect (V4L2 direct) |
| Detection (`spotd`, full frame) | < 1 ms | < 0.5 ms | 0.15 ms |
| **Exposure → spot on the Pi** | **~12–15 ms** | **~8–10 ms** | **~1.85 ms** |

Takeaways:
- **The calibration rig is fine as is;** latency only shifts the matching window.
- **For tracking, the libcamera path costs ~5–8 ms of buffering on top of the readout.** The direct V4L2 path from the crop evaluation (ROI, `roi_test.c`) avoids it: ~1.85 ms from exposure to packet. Use that for the loop.
- **The galvo ramp is a design choice:** at the current 0.1 V/update a 4 V jump takes 10 ms. The mirrors settled without overshoot even at that rate, so a faster ramp (the other scripts allow 1 V/ms) is worth testing for the loop. *2026-12-02:* the ramp was removed from `galvo_move.py` (tracker, zero, `galvo_path.py`): each move is now one DAC update straight to the target, and `follow3d_crop.py`'s `--max-step` is off by default. `galvod.py` (calibration rig) still ramps.
- The loop's lead time is then roughly: exposure→detection ~2 ms + UART/compute ~0.5 ms + DAC ramp (step-dependent, 1–10 ms) + mirror settle (< 4 ms) + half the frame period.
