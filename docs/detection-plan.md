# Detection plan: finding the dark object reliably without a neural net (2026-12-02)

What to change in the object detector, in which order, and how to measure each step. It builds on [detection-dev.md](detection-dev.md) (the v2 detector and its failure modes) and on the band tracker's first ball run ([crop-tracking-2026-12-02.md](test-reports/crop-tracking-2026-12-02.md)). Work happens in Python first (`detect_ref.py`, `detect_eval.py`); the port to C (`aimcam_crop.c`) comes after, once the numbers are settled.

## Status (2026-12-02, evening)
Step 0 is done for one scene: [detection-data-2026-12-02.md](test-reports/detection-data-2026-12-02.md). What changed against this plan:
- **Recording:** `aimcam_crop -R` keeps every 3rd band frame to the SD card instead of 5–10 s bursts in RAM; nothing was dropped.
- **Camera A's misses are mostly the laser glare** (60 %), then the dim wall. The flicker made no difference in that run.
- **Shadows can be as dark as 0.4–0.5** of the wall with a close lamp. A single hysteresis growth (step 3) merged the object with them, so the prototype (`tools/detect/detect2.py`) uses three darkness levels and keeps, per object, the blob with the sharpest outline. It also has a hard-edge test against shadow cores, and fills the glare inside a dark ring (part of step 5).
- **Noise:** the analytic noise model σ² = 1 + 0.15·B fits both cameras. A per-pixel σ map isn't needed for now.
- **Result:** found 96.2 % (A) / 97.9 % (B) against 89.9 / 97.0 % for v2, with no blobs in the empty scene. Open: heavy glare (~55 %), centring (needs labels independent of v2), the C port's time budget.

## Where we are
- **The detector is a fixed rule:** a pixel is dark if it is below 50 % of the learned background, with a second pass at 35 % and a streak pass at 80 %. A pixel whose threshold would be under 15 grey levels is switched off ("too dark"). Blobs need 300 px (150 near the laser), at most 3000 px.
- **In good light the object is easy.** November's throw at 250 fps (`recordings/rec_20261102_221531`, background ~100 grey levels, 2–3 % of the wall too dark) measures like this:

  | | Object | Its shadow | Hand |
  |---|---|---|---|
  | Brightness / background, median | **0.26** | 0.68 | 0.64 |
  | Darkest 10 % of its pixels | 0.07 | 0.52 | 0.47 |
  | Edge sharpness (gradient per grey level of contrast) | **0.18** | 0.11 | 0.17 |
  | Size | 870 px | 1275 px | 1550 px, touches the frame edge |

  Shadows fail on darkness and edge sharpness; hands fail on size, shape and the frame edge.
- **In tonight's run the light was the problem:**
  - 72 % of the background was too dark for the rule (55–58 % earlier that evening, 2–3 % in November).
  - Camera A saw the ball in only 52–64 % of frames where it was left of centre in A's image, against 82–88 % right of centre and 93–95 % for camera B. The same ball, the same code, a different piece of wall behind it.
  - Camera A also missed 2 of every 4 frames in some stretches: the lamp's 100 Hz flicker (±12 % at 1 ms exposure).
- **Not yet in this picture:** the detection set from 2026-12-01 (`recordings/detection-set-2026-12-01`) is not on this machine. Nothing from the band tracker has been recorded as images yet.

## What makes the object unique
1. **Darkness against the noise, not only against the background.** A black ball sends almost no light back. Against a bright wall that's a ratio of ~0.25. Against a dim wall the ratio rises, but the difference is still many times the sensor noise, if the noise is known.
2. **A hard edge.** A shadow on the wall is soft (penumbra), the object's outline is sharp. At 1 ms exposure a ball at 3 m/s blurs ~1.5 px, so this now holds for moving balls too.
3. **A compact round shape whose size matches its distance.** A ball of radius R at depth Z is a disc of radius f·R/Z pixels in both cameras (f ≈ 475 px at 640x400). Hands, arms and shadows don't match.
4. **Smooth motion that agrees in both cameras.** The 2D and 3D filters already predict where it must be.

The current rule uses only a crude form of 1 (a fixed ratio) and 3 (size limits). The plan uses all four, with the order chosen by expected gain.

## Step 0: data to work on (first session)
Nothing below can be judged without frames.
- **Run 1 (diagnosis):**
  - Build the band tracker on both Pis.
  - Run camera A with `-s /tmp/bgA.pgm -w /tmp/missA` and camera B with `-s /tmp/bgB.pgm -w /tmp/missB`.
  - Move the ball over the whole field of view, slowly and fast.
  - The threshold maps show at a glance which parts of each camera's wall are blind; the `-w` frames show what the ball looked like when it was missed.
- **Run 2 (data set):** add a recording option to `aimcam_crop` that writes every band frame plus its band and gain (RAM queue as in `aimcam -W`, a few seconds at a time). 400 fps × ~80 KB per band ≈ 32 MB/s, so record bursts of 5–10 s into /tmp, then copy. Content, each with both cameras:
  - the ball moved by hand everywhere in view;
  - throws;
  - the ball held in a hand;
  - a hand alone;
  - people walking behind;
  - the laser on and next to the ball;
  - the empty scene for several minutes, for false blobs and background drift.
- **Labels:**
  - Ball centre and radius per frame, semi-automatic. Take the 3D track from both cameras plus the filter, smooth it over the whole sequence (a forward-backward pass), and project it into both images.
  - Hand-check every frame where the label and the detector disagree. A small click tool in Python (show the band, click the centre) is enough.
  - Also hand-label ~300 frames at random, to measure how good the automatic labels are.
- **Metrics,** each per camera and per scene region:
  - recall, the ball found within 1 radius;
  - false blobs per frame without a ball;
  - centroid error against the label, in px;
  - time per band frame on the Pi 3B.

## Step 1: the scene (largest effect, no code)
The detector can only use contrast that is there. Three changes, in order of effort:
1. **Even, flicker-free light on the wall behind the play area.** An LED panel or strip with a DC driver (no PWM dimming), aimed at the wall, not at the cameras. Aim for every wall area the ball passes in front of to be at least ~60 grey levels at today's exposure and gain. This also removes the flicker problem at its source.
2. **Or near-infrared light:** a 850 nm LED floodlight (DC) on the wall. The OV9281 is sensitive at 850 nm and people don't see it, so it can be strong. Check:
   - whether the ball is still dark at 850 nm (some black plastics reflect IR);
   - whether the laser spot stays visible (no IR-pass filter, or a long-pass filter that still passes the laser's wavelength).
3. **A startup check in `aimcam_crop`:** after the background is learned, print the share of the field of view where a ball of the expected size would be detectable (see step 2's noise model). It turns "it works worse tonight" into a number before the run starts.

## Step 2: background model with noise and flicker
Replaces the fixed 50 % rule and the "below 15 is blind" cut.
- **Per pixel, learn three things.** Background learning already collects every pixel in 4 flicker phases:
  - the mean background B;
  - the temporal noise σ (from the same samples: the spread within a phase);
  - the flicker modulation m = (brightest phase − darkest phase) / 2B.
  Store σ and m at 8 bits each. That's 2 × 256 KB more per camera.
- **Flicker per pixel instead of per frame:**
  - Per frame, estimate one flicker value a (as today's gain, but as a regression on m: a = Σ m (p/B − 1) / Σ m²).
  - The expected background is then B (1 + a m). Areas lit by the lamp flicker, areas lit by daylight don't, and both are right.
  - Cost: one multiply per pixel through a lookup table, as today's gain.
- **Slow background adaptation:** pixels that are not part of a blob and not near the band's target follow drift with a long time constant (tens of seconds). Tonight the dark share rose from 55 % to 72 % within an hour.
- **Measure:** the per-pixel noise in the empty scene; the flicker residual after the per-pixel model (target: under 2 % of the background where m is large); false blobs per frame in an hour of empty scene.

## Step 3: dark pixels by significance, grown with hysteresis
- **Score per pixel:** z = (B' − p) / σ', with B' the flicker-corrected background and σ' including the noise and a floor for small backgrounds. Plus the ratio r = p / B' as today.
- **Seeds:**
  - z ≥ Z_seed (≈ 8) and r ≤ R_seed (≈ 0.45), so the pixel is very unlikely to be noise and clearly dark;
  - in dim areas, where r can't get that low, z ≥ Z_seed alone, with a larger Z_seed (≈ 10).
  - This replaces the "blind" cut: a dim area is only blind if the ball can't be told from the noise there.
- **Growth:** from each seed, fill neighbours with z ≥ Z_grow (≈ 3). This is hysteresis thresholding, as in Canny edge detection. The ball's full disc comes back, even its less dark rim, while a shadow that is never deep enough to seed never starts a blob. It replaces passes 1 and 2 (50 % and 35 %) with one pass that adapts to the light.
- **Shadow touching the ball:** grow only into pixels that are not much brighter than the ones already in the blob (a step test on r). A soft shadow joins with a gentle slope, the ball's edge is a step. If this isn't enough, keep the core pass as a fallback.
- **Measure:** recall and false blobs against v2 on the same frames, per scene region; the region table above should become flat.

## Step 4: score blobs instead of yes/no rules
Every blob gets features; the detector reports the top k by score, with the score, instead of anything that passes fixed limits.
- **Features:**
  - area against the expected area π r_exp², with r_exp from the 3D filter's depth (sent to the camera with the hints) or, without it, from a configured ball size range;
  - roundness and fill: the area against the ellipse of the same second moments, using the filled outline as today;
  - **edge sharpness:** median gradient on the outline per grey level of contrast (0.18 object, 0.11 shadow in November's frames);
  - contrast: median z and median r inside;
  - touching the frame edge or a band edge;
  - distance to the camera's own prediction, in σ of the prediction.
- **Score:** a log-likelihood ratio, object against "not object", one term per feature. The two distributions per feature are measured on the labelled set from step 0. With a few features that's a lookup table each, no training framework, and every term can be printed and checked.
- **Size gating:**
  - With the expected radius known, the minimum blob size scales with it. A ball at 1.5 m is ~120 px at 640x400, below today's 300 px minimum.
  - The maximum shrinks too: a hand is rejected long before 3000 px.
- **Measure:**
  - ROC curves (recall against false blobs per frame) for the score against v2's rules;
  - how often the true ball is the top-ranked blob, which matters because `follow3d` tries the top k.

## Step 5: the laser on the ball
The better the aim, the more often the laser lights the ball. Today a blob near the laser needs only half the size.
- **Use the outline, not the interior:**
  - The glow brightens the ball's inside, but its silhouette against the wall stays dark at the rim.
  - Near the commanded laser position, look for a dark ring: radial profiles from the predicted centre, at 16–32 angles. Find the dark-to-bright edge on each and fit a circle (least squares).
  - That gives the centre and radius to sub-pixel precision even with a bright middle, and also for a ball cut by a band edge (only the visible arc is fitted).
- **Or switch the laser off during the exposure:** gate the laser with a MOSFET from a GPIO, timed from the frame sync (the frames are locked to a known pulse).
  - At 1 ms exposure per 2.5 ms frame, the laser is on 60 % of the time; every Nth frame keeps it on, for the miss measurement.
  - This removes the glow problem completely; it costs a laser driver stage and a visible dimming.
  - Already planned in [calibration.md](calibration.md) for the miss measurement.
- **Measure:** recall and centroid error in frames with the laser within 1 radius of the ball, with the fit against without.

## Step 6: sub-pixel centre in the tracking window
- While a target is followed, the camera knows its position to ~1 px and its radius. A circle fit to the outline (step 5's radial edges) in a window of a few radii is cheap (≈ 32 profiles × 20 px) and more exact than the dark-pixel centroid, which a glow, a shadow or the band edge pulls aside.
- Report both. `follow3d` uses the fit when its residual is small.
- **Measure:** centroid error against hand labels; the 3D ray gap of used pairs (0.9 mm median today) should shrink.

## Step 7: checks in 3D (`follow3d_crop.py`)
- **Size consistency:** the two blobs' radii must match f·R/Z at the triangulated depth, within ~25 %. That rejects a hand and a shadow that happen to lie on the same epipolar line.
- **Expected radius to the cameras:** send it with the hints, so step 4's size gating works when the ball is far away.
- **Use every camera's top k with scores:** choose the pair by the sum of both scores, the epipolar error and the distance to the 3D prediction, instead of the smallest ray gap alone.
- **Measure:** pairs where both cameras see the ball but no pair agreed (10 % of followed frames tonight); wrong pairs (3D positions off the labelled track).

## Order and decisions
1. **Step 0, run 1** (diagnosis with `-s`/`-w`), and in the same session **step 1.3** (detectable share). It tells whether tonight's problem is mostly light; if so, step 1.1 or 1.2 comes first.
2. **Step 0, run 2** (data set and labels). Everything after this is measured on it.
3. **Steps 2 and 3** together (noise model, per-pixel flicker, hysteresis): the core change, expected to remove most of camera A's region dependence.
4. **Step 4** (scoring): mostly fewer false blobs and better choices among blobs.
5. **Steps 5 and 6** (outline fit), or the laser gating instead of step 5 if the hardware is simple.
6. **Step 7** in `follow3d`, which can go in at any point.
7. **Port to C** (`aimcam_crop.c` and the Pi 4B loop), with `detect_ref.py check` showing identical blobs for every recorded frame, as for v2.

**Targets,** on the labelled set, per camera:
- recall ≥ 98 % wherever the ball is in front of the wall;
- false blobs ≤ 0.05 per frame in the empty scene;
- centroid error ≤ 0.5 px median;
- ≤ 0.6 ms per band frame on the Pi 3B (today ~0.8 ms).

**Budget check for the C port:** steps 2 and 3 add a lookup and a multiply per band pixel and the growth (as today's fill). Step 4 is per blob, step 6 per target. On the Pi 3B the band (48–160 rows) leaves room; the full-frame search frames are the expensive case and can keep the cheaper v2 rule if needed.

## Risks
- **Black at 850 nm:** some black materials are bright in near-infrared. Check the ball under the IR light before buying more.
- **Labels from the tracker are biased** towards what it already sees. The random hand-labelled frames measure how much.
- **A per-pixel noise model needs enough samples:** 8 per phase gives σ to ±25 %. Learn longer (2 s) or combine neighbouring pixels.
- **Hands holding the ball** stay hard: the ball's outline is partly hidden. The outline fit with a partial arc helps; a held ball can't be the laser's target anyway (laser safety).
