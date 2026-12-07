# Detection development (2026-12-01)

How the object detector of the stereo tracker was improved from recorded frames, and how to continue. The detector is aimcam's `-T` mode ([`aimcam.c`](../tools/track/aimcam.c)). [`detect_ref.py`](../tools/track/detect_ref.py) is the same detector in Python, for working offline.

<p align="center"><img src="images/detection-v2-examples.jpg" alt="Five failure modes, v1 against v2" width="80%"></p>

## Data

Two tracking runs with frame recording (`aimcam -W`, see the README). The object is a dark ball hanging on a string in front of a wall. A lamp lights the middle of the wall. At 9.6 ms exposure and gain 16, 55–60 % of the background is below 30 grey levels ("too dark" for the old rule).

| Run | Camera | Frames recorded | What is in it |
|---|---|---|---|
| run 1, 22:22 | B (Pi 4B) | 1901 | ball swinging and tracked, laser on or next to it; hand and shadows in view. Camera A recorded nothing (its run had hit the size cap earlier). |
| run 2, 22:27 | A (Pi 3B) | 1221 | ball thrown fast; hand reaching in and grabbing it; ball hanging still at the end with the laser beside it. 157 frames dropped (the 3B's SD card takes ~22 frames/s). |
| run 2, 22:27 | B (Pi 4B) | 425 | same throws from the other side; soft body shadows; laser glow at the top edge. |

The originals are in `recordings/2026-12-01_run1/` and `recordings/2026-12-01_run2/`. The `recordings/` folder is not in git.

**Extracted set:** `recordings/detection-set-2026-12-01/`, 1691 frames (419 MB) with their backgrounds and `labels.csv`. To regenerate it:

```
python tools/track/detect_eval.py extract recordings/detection-set-2026-12-01 \
    recordings/2026-12-01_run1/frames_20261201_222251_B \
    recordings/2026-12-01_run2/frames_20261201_222744_A recordings/2026-12-01_run2/frames_20261201_222746_B
```

| Category | Frames | Meaning |
|---|---|---|
| `laser` | 1273 | ball within 30 px of the laser spot (or of its brightest point when the spot is too big) |
| `disc` | 397 | ball within 15 px of the background's bright mask, where the galvo was parked while the background was learned |
| `lost` | 231 | v1 (the live detector) lost the ball here |
| `hand` | 327 | v1 reported a blob over 3000 px: a hand, an arm, or the ball held in a hand |
| `streak` | 14 | v2's streak pass fired; all 14 checked by eye as throws: run 2 A 1475, 4104, 4775; run 2 B 1301, 1609, 1611–1613, 2307–2309, 3930, 4181, 4601 |
| `noball` | 270 | no ball, but the frame changed (every 5th): shadows, laser glow, people. Material for false blobs. |

Columns of `labels.csv`:
- `file`, `source`, `seq`, `categories`
- `ball_u`, `ball_v`, `ball_ref`
- `laser_u`, `laser_v`, `spot_status`
- `v1_hit`, `v2_hit`, `v1_blobs`, `v2_blobs`

**Ball positions are not hand-labelled.**
- The live detector's ball-sized blobs (200–1600 px) are linked frame to frame into a track.
- Gaps of up to 30 frames inside the track are filled by linear interpolation.
- Where v2 finds a blob within 30 px of that position, its centroid is used (`ball_ref` = `…+v2`).

This is good enough to count hits within 30 px; samples of every category were checked by eye. It is biased towards what the detectors see:
- longer gaps aren't counted;
- in the old detector's positions, a ball cut in half by the laser mask sits ~25 px off-centre.

Hand labels would be the next step for finer work.

## Failure modes found, and the changes (v2)

| # | What happened | Why | v2 change |
|---|---|---|---|
| 1 | Ball invisible in a disc ~30 px wide around the wall's centre, e.g. 27 frames in a row on camera A | The background is learned with the galvo parked at the centre. Everything within 8 px of its bright spot was switched off (`thr = 0`), so the ball wasn't dark there either. | **Fill:** the background under the mask is the mean of the unmasked background within 20 px (integral images, done once per background). |
| 2 | Ball lost when the laser hits it or sits next to it | The spot and its glow cover part of the ball, leaving fewer than 300 dark px. | **Laser rule:** a blob with a pixel within 30 px of the laser needs only 150 px. The laser position is the spot, or its brightest point when the spot finder rejects it as too big (spot.h now returns that point). |
| 3 | Ball clearly dark but no blob at all (≈450 dark px around it) | At 50 % the ball is joined to a soft shadow on the wall (its own, or a hand's). The joined blob fails the darkness test (average above 0.7 of the thresholds) or is too big. | **Cores:** a second pass at 35 % of the background (min 150 px, 75 near the laser) finds the very dark ball alone. Its blobs are added where pass 1 has nothing within 15 px. |
| 4 | Hand and arm reported as blobs (thousands of px); in 3D they can match | track.c's rule has no size limit. | **Size cap:** blobs over 3000 px are rejected (the ball is 400–600 px at ~0.6 m). |
| 5 | Thrown ball not detected at all | At 9.6 ms exposure a ball at ~10 m/s smears over ~75 px. Each pixel is covered for a quarter of the exposure, so the streak is only ~30 % darker than the wall (pixel/background ≈ 0.7). | **Streaks:** only when passes 1 and 2 find nothing, a third pass at 80 % of the background looks for one: 300–4000 px, at least 2:1 elongated, 18–40 px wide, ≤ 100 px long, filling its moment rectangle (0.7–1.2), ≥ 6 grey levels below its thresholds on average. Its centroid is the ball at mid-exposure. Reported with object mode 3. |

All of this is `aimcam -T -V 2`, the default. `-V 1` is the old rule exactly. The constants are `V2_*` in aimcam.c and the matching names in detect_ref.py.

**v3 for distance (aimcam_crop, 2026-12-02).** At 2–3 m the ball is only 30–70 px (8 px across). v2 found it in 0 % of frames beyond 1.5 m: blobs needed 300 / 150 px, and a background below grey 30 was blind (half of the dim wall). v3 changes three things:
- Thresholds are ratios above the black level, 4 at 640x400: `thr = 4 + (bg − 4) × 50 %`. The darkness test uses the same rule, with a limit of 0.8.
- Only background less than 10 above black is blind.
- Blobs need 12 px (cores: 8).

Tested on `recordings/ball_20261202` (ball on a string, 0.5–2.5 m, `tools/record_ball.sh`):
- The ball is among the blobs in 98 / 91 / 90 / 87 % of frames at < 1 / 1–1.5 / 1.5–2 / 2–2.6 m.
- About 4 other blobs per frame, mostly the person holding the string.
- Live on the Pi 4B with an empty scene: no blobs, 0.74 ms per frame.

follow3d_crop scales the ray-gap limit and the filter's measurement error with depth beyond 1 m. `detect_ref.py` has it as version 3. aimcam_crop has no replay, so C and Python were not compared frame by frame.

**Tried and dropped:**
- **Ratio 60 % instead of 50 %:** 463 of 1399 tracked frames lost, because the ball merges with shadows.
- **Growing blobs through the laser glow:** the ball merged with barely-dark pixels around the spot and failed the darkness test. 66 frames lost.
- **Seeing a dimmer background** (threshold minimum 8 instead of 15, plus at least 6 grey levels of contrast): 13 more lost frames recovered, but false blobs doubled (0.29 → 0.54 per frame without ball). The cores pass covers most of those frames anyway.

## Results

`python tools/track/detect_eval.py eval <frames dirs>`, hits within 30 px of the ball:

| | v1 | v2 |
|---|---|---|
| Run 1 B: all ball frames | 1400 / 1589 | **1589 / 1589** |
| – laser near the ball | 1078 / 1212 | 1212 / 1212 |
| – ball over the background disc | 209 / 337 | 337 / 337 |
| – frames v1 lost | 0 / 189 | 189 / 189 |
| – hand in view as well | 157 / 207 | 207 / 207 |
| Run 2 A: all ball frames | 950 / 992 | **991 / 992** |
| – laser near the ball | 7 / 44 | 44 / 44 |
| Run 2 B: all ball frames | 115 / 115 | 115 / 115 |
| Throws (streaks), checked by eye | 0 / 14 | 14 / 14 |
| Run 1 B: blobs > 60 px from the ball, per frame | 0.35 | 0.22 |
| Run 1 B: blobs per frame without ball | 0.29 | 0.18 |
| Run 2 A / B: blobs per frame without ball | 0.00 / 0.07 | 0.03 / 0.08 |

Many of v2's "blobs without ball" are the ball itself, in stretches the reference leaves out (gaps over 30 frames).

**C and Python agree.** `replay.sh` on the Pis and `detect_ref.py check` give identical blobs for all 3547 recorded frames: v1 and v2 for camera B, v2 for camera A.

**Cost per frame**, live, empty scene, so the streak pass runs every frame:

| | v1 | v2 |
|---|---|---|
| Pi 4B | 0.67 ms | 0.88 ms |
| Pi 3B | 3.20 ms | 3.67 ms (p99 4.2 ms) |

Camera A's extra ~0.5 ms adds to the pair latency. A 10 s run gave 7.0 ms median, as before.

## Also changed in recording

- Frames where the spot finder called the laser "too big" (status 2) were all recorded, because the spot's glow counted as change. Its surroundings are now left out using the brightest point, as for a normal spot.
- Soft body shadows still trigger recording, which is intended (they are useful negatives).

## Open points, next steps

- **Exposure.** 9.6 ms of a 10 ms frame turns every throw into a faint streak. Shorter exposure (`aimcam -e`, lines of 8 µs) with more gain (`-g`) would keep the ball dark and round. Test 3–5 ms against the noise in the dim parts of the wall. This would help more than any detector change.
- **Use the streak.** Its direction and length give the ball's velocity in that frame (length − ball width ≈ speed × exposure). follow3d could use it for prediction instead of treating a streak like a ball.
- **3D size check in follow3d.** The blob size should match the ball at the triangulated depth (area ≈ π (f·R / Z)²). This would reject hands and shadows that still match in 3D.
- **Hands under 3000 px** are still reported (see the figure, run 1 B 2293). A ball held in a hand is rejected with the hand.
- **Dim wall.** About 55 % of the background is too dark for any of the rules. Lighting the wall evenly, or a shorter exposure with more gain, changes this more than thresholds can.
- **Hand labels** for the extracted set, so detectors can be compared without the reference coming from a detector.
- **Recording.** Camera A drops frames when the scene stays busy (SD card). A faster card, or recording only every n-th frame of a long episode, would help.

## Workflow for the next change

1. Record: run the tracker as in the README; both cameras record changed frames.
2. Copy only the run's folders to `recordings/<date>_runN/` (tar over ssh, see the README).
3. Look: `detect_eval.py eval <dirs>` for numbers, `detect_eval.py extract` for a labelled set.
4. Change the detector in `detect_ref.py` first, and measure it the same way.
5. Port it to `aimcam.c`, behind `-V` if it should stay switchable.
6. Check that C and Python agree. On a Pi:
   ```
   tools/track/replay.sh <frames dir> -V 2 > out.txt
   ```
   Then on the PC:
   ```
   python tools/track/detect_ref.py check <frames dir> out.txt 2
   ```
   Every frame must be identical.
7. Build on both Pis (`gcc -O3 -Wall -pthread -o aimcam aimcam.c -lm`) and check `proc_us` live.
