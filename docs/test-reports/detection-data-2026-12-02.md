# Detector data and a first new detector, 2026-12-02 (evening)

Step 0 of [detection-plan.md](../detection-plan.md): recorded band frames from both cameras while the band tracker followed the hanging target with the laser on, labelled the target from the 3D track, measured where today's detector (v2 rule) misses, and tried a new detector on the same frames (Python prototype `tools/detect/detect2.py`, not yet in `aimcam_crop`).

## Summary
- **Camera A's misses are mostly the laser:** 60 % of its misses are frames where the laser glare covers more than a quarter of the object. In those frames it found the object only 16 % of the time (camera B: 59 %). The next cause is the dim wall (25 % of A's misses, 52 % of B's).
- **The prototype detector** finds the object in **96.2 %** of camera A's frames (v2: 89.9 %) and **97.9 %** of camera B's (v2: 97.0 %). It reports no blob in 11,214 frames of the empty scene, and its top-scored blob is the object in 96 % / 98 % of frames (v2's darkest blob: 83 % / 87 %).
- **Not solved yet:**
  - heavy glare: 53–56 % found, up from 1 % / 27 %;
  - the very dim wall below 25 grey levels: about half found, from 0–3 %;
  - centring: the prototype's centre is within 3.2 px of the label in 90 % of frames, v2's within 1.7 px. But the labels come from v2's own centres (see below), so this isn't settled.
- **Flicker didn't matter in this run:** recall is the same in all 4 flicker phases (A 89–91 %, B 97 %).

## Setup
- **Rig:** the band tracker (`aimcam_crop`, `follow3d_crop.py`) at 400 fps, 1 ms exposure, gain 154, laser on and aiming.
- **Zero and delay test:** zero 1.88 mrad median; D = 0.85 ms.
- **Target:** the black object hanging on its cable, moved by hand. It's about 15 px in radius at ~0.7 m, consistent with a 20 mm radius.
- **Scene:** the wall lit by one lamp in the middle, dim towards the edges.
  - Background median 23 (A) / 27 (B) grey levels.
  - 58 % of each image is "too dark" for the v2 rule.
- **New recorder** (`aimcam_crop -R dir [-N n]`):
  - What it keeps: the raw band of every learning frame, every 3rd frame while following, every 15th while searching. That cycles through all 4 flicker phases.
  - How: a RAM ring and a writer thread, to the SD card.
  - Cost: no measurable effect on the frame loop. No frames were dropped in either run (the Pi 3B's card writes 12 MB/s, the Pi 4B's 33 MB/s).
  - Reader: `tools/detect/bands.py`.
- **Runs** (data in `recordings/bands-2026-12-02/`, git-ignored, 2.2 GB):
  - **Run 1, 3.5 min, empty scene:** the target was never in view. It gives the noise model and the false-blob test.
  - **Run 2, 4 min, target in view:**
    - 76,494 pairs, 28,846 used, ray gap 0.8 mm;
    - 19,183 (A) / 19,784 (B) recorded frames;
    - about 12,000 per camera with the target wholly inside the band.
- **Labels** (`tools/detect/label.py`):
  - **Method:** a constant-acceleration Rauch–Tung–Striebel smoother over the used 3D points (139 outliers > 15 mm dropped; 144 segments, 85 s of track). It is projected into each recorded frame; camera A's frames go onto camera B's clock through the pairs. Radius f·20 mm / Z.
  - **Accuracy:** against camera B's followed blob, 0.41 px median and 2.0 px at the 90th percentile.
  - **Bias:** the labels come from v2's detections, so they lean towards v2: wherever both cameras lost the object for more than 30 ms there's no label.

## Where v2 misses (`tools/detect/detect_eval.py`)
| | Camera A | Camera B |
|---|---|---|
| Found, target wholly in the band | 89.9 % | 97.0 % |
| Laser glare over > 25 % of the object: share of frames / found / share of misses | 7 % / 16 % / **60 %** | 3 % / 59 % / 35 % |
| Wall under the object < 40 grey levels (no glare) | 13 % / 80 % / 25 % | 11 % / 86 % / **52 %** |
| Other | 80 % / 98 % / 15 % | 86 % / 100 % / 14 % |
| Found by wall brightness 25–40 / 40–60 / > 60 | 79 / 90 / 93 % | 87 / 99 / 99 % |

What the missed frames show:
1. **Laser glare:**
   - At gain 154 the spot blooms over half the object or more, leaving a dark ring with a grey fringe.
   - v2 then sees a ring or arcs under 300 px, and the darkness test fails.
   - In camera A the glare is bigger and more frequent than in B.
2. **Dim wall:**
   - With the wall at ~30 grey levels the object is at 6–9: about 20 grey levels darker, ~8σ.
   - The 50 % rule needs a threshold of at least 15, i.e. a wall of at least 30. So the object falls on "blind" pixels and is cut into pieces.
3. **The cable:** it joins the object to the band edge, and v2 then drops the object as cut by the band.
4. **Shadows are dark in this light:**
   - The lamp is close, so the object's own shadow next to it, and the user's body and arm shadow, reach ratios of 0.4–0.5.
   - In November's light a shadow stayed above 0.68.

## Noise
In the empty scene, the residual of a frame against the background (scaled by its flicker gain, as `aimcam_crop` does) follows shot noise: σ² ≈ 1.0 + 0.15·B (σ = 1.6 grey levels at B = 10, 2.5 at 32, 3.6 at 75, 4.1 at 120). Both cameras are the same.

## Prototype v3 (`tools/detect/detect2.py`)
Per band frame, with e = background × flicker gain:
1. **Significance:** z = (e − p) / σ(e), with the σ above. Seeds need z ≥ 6 and at least 8 grey levels of darkness.
2. **Three darkness levels** (p ≤ 0.50, 0.38, 0.27 × e, each with z ≥ 4).
   - At each level, the dark pixels plus laser glare (p ≥ e + max(5σ, 25)) are closed (radius 1), then opened (radius 2: cuts off the cable).
   - Then they are split into components with ≥ 20 seeds.
3. **Filling:**
   - holes inside a blob are filled;
   - if the blob's row and column spans contain ≥ 10 glare pixels, the spans are filled too. That closes a broken dark ring around the laser spot.
4. **Shape tests:** 120–6000 px, at least 30 % dark, elongation ≤ 2.5, fill (area / moment ellipse) ≥ 0.55.
5. **Hard-edge test:** the wall 2–4 px outside the blob minus the blob's dark pixels ≥ 0.3 in ratio. This removes the compact cores of soft shadows, which the deeper levels otherwise turn into round blobs.
6. **One object at several levels:** keep the blob with the sharpest outline (median gradient along its border). The object's own edge beats the soft edge of a shadow merged with it at the loose level.
7. **Order:** score = Σ min(z, 15) over the dark pixels; the blobs are sorted by it.

| | v2 (A / B) | v3 (A / B) |
|---|---|---|
| Found | 89.9 / 97.0 % | **96.2 / 97.9 %** |
| … with glare (ratio ≥ 0.8 under the object) | 1 / 27 % | 53 / 56 % |
| … ratio 0.5–0.8 | 65 / 86 % | 95 / 86 % |
| … wall < 25 grey levels (43 / 39 frames) | 0 / 3 % | 51 / 62 % |
| … wall 25–40 | 79 / 87 % | 93 / 90 % |
| Top blob is the object | 82.7 / 86.7 % | 95.8 / 97.6 % |
| Other blobs per frame, target in view | 0.000 / 0.002 | 0.055 / 0.055 |
| Blobs in the empty scene | 4 of 87,457 frames / 0 (frame lines) | 0 of 5,831 / 0 of 5,383 (recorded frames) |
| Centre vs label, median / p90 | A 0.39 / 1.66, B 0.38 / 1.64 px | A 0.47 / 3.19, B 0.56 / 3.24 px |

**Centring:** the labels are v2's triangulated centres, and in the glare frames those sit on the laser spot rather than in the middle of the dark disc. The v3 blob is the whole silhouette (dark ring plus glare). Which centre is right needs labels that don't come from either detector: hand clicks or step 6's circle fit.

**Cost:** 5.8 ms per frame in numpy on the Mac. For the C port the levels must not triple the work. The plan is one pass that stores each pixel's level, with components only around seeds, and the sharpness test only for candidates.

## Other findings
- **The Pi 3B is near its limit while searching:** 2.1–2.4 ms per frame with the 160-row search band, out of 2.5 ms. It loses a few frames per 2 s; the recorder adds nothing.
- **The 10 Hz sync pulse must be started after every reboot** (`sudo ~/llts/tools/sync/pulse.sh` on the Pi 4B). Without it, follow3d_crop got no pairs and the zero failed ("no frames from the Pi 3B").
- **After a reboot the galvo DAC starts at 0 V** with no saved position. The first run's zero then failed before moving; ending a run parks it at 5 V again.

## Next
1. **Glare:**
   - Step 5's circle fit to the dark outline. It should recover most of the remaining glare frames and gives an unbiased centre.
   - Or the laser gating with a GPIO.
   - Lowering the gain only while the laser is on the object isn't possible with a global gain.
2. **Centring check** with ~300 hand-clicked frames.
3. **More data:** throws, and the dim edges of the wall. The data so far has the object mostly in the bright middle.
4. **C port of v3 into `aimcam_crop`,** with a time budget: ≤ 0.6 ms per tracking band on the Pi 3B. The search band must get cheaper too (2.2 ms now).
