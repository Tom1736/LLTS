# Calibration: beforehand and in real time

How the cameras, the stereo pair and the galvo are calibrated before a run, and which parts keep themselves up to date while the system runs.

**Status:** camera intrinsics run today ([`tools/calib/`](../tools/calib/README.md)). The stereo and galvo steps and the online updates described here are the plan; their tools do not exist yet.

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
