# Dual-rate pipeline (plan.md), 2026-12-08

One slow camera that always sees the whole frame, one fast camera that only reads a band of rows. Built from `plan.md`, next to the band tracker (`follow3d_crop.py`, `aimcam_crop.c`), which stays as it was. The detector is still v3 (same rules as `aimcam_crop` / `detect_ref.py`). Its background is no longer learned once: it keeps updating.

**Status:** built and tested offline only (replay of recorded frames, simulation, a dry run with fake cameras). Not yet run on the Pis.

| Part | Where | What it does |
|---|---|---|
| [`slowcam.c`](../tools/track/slowcam.c) | Pi 3B, camera A | 1280×800 (the sensor's maximum), 10 ms exposure, gain 64, 50 fps, frame-locked to the pulse. No cropping. Frames it has no time for are dropped. |
| [`fastcam.c`](../tools/track/fastcam.c) | Pi 4B, camera B | A copy of `aimcam_crop.c`: a band of the 640×400 mode at 400 fps. Search window in the band, idle mode, background that keeps updating. |
| [`det3.h`](../tools/track/det3.h) | both | Detector v3 at any resolution, on a window. The background keeps updating, and the thresholds are rebuilt a few rows per frame. |
| [`dual_core.py`](../tools/track/dual_core.py) | Pi 4B | Fusion: frame parser, camera A's frames on the Pi 4B's clock, a 3D EKF fed by each camera's ray at its own time, and the TRACK / ACQUIRE / CONFIRM modes. No hardware imports. |
| [`follow3d_dual.py`](../tools/track/follow3d_dual.py) | Pi 4B | Starts fastcam and reads camera A's lines (UART + UDP). Sends commands, aims the galvo, writes logs. The galvo zero, background relearn and delay test come from `follow3d_crop.py`. |
| [`slowcam.sh`](../tools/track/slowcam.sh), [`start_dual.sh`](../tools/track/start_dual.sh) | Pi 3B, Mac | Build if needed and start. Both clean up as `start_tracking.sh` does. |
| [`sim_dual.py`](../tools/track/sim_dual.py) | anywhere | Offline test of the fusion: a simulated ball, both cameras' timing, misses, distractors and an occlusion. |

## How plan.md maps onto it
- **One camera at 50 fps, the other at maximum speed.** Camera A (Pi 3B) is the slow one and camera B (Pi 4B) the fast one:
  - The fast camera feeds the galvo loop. On the Pi 4B its lines never cross the UART, so it has the lowest latency.
  - The slow camera's 50 lines/s over the UART are no load.
  - In acquisition, the slow camera's whole-frame search is the heavy job. The Pi 3B does nothing else.
- **The fast camera's crops are recomputed "whenever possible / necessary".** fastcam computes the band after every frame. Two policies for when it is written:
  - Default: rewritten only when the target would leave the band ("necessary").
  - `-A`: rewritten centred on the prediction every frame ("possible").

  Which is better needs the latency numbers. Both are logged: band writes per 2 s, and `proc_us` per frame.
- **The slow camera doesn't crop and discards extra frames.** After each search, slowcam takes every waiting buffer. All of them go through the frame sync, so the lock holds, but only the newest is searched. `drops` in the frame line counts the rest.
- **Small search window, predicted by a second-order Taylor step, grown if nothing is found until the next frame arrives.** Both cameras do this:
  - Centre: the predicted position for this frame.
    - Camera A: the fusion's `pred`, i.e. the 3D filter projected into A for the middle of that frame's exposure. Without one, its own 2D filter.
    - Camera B: its own constant-acceleration filter.
  - Half-size: radius + 3σ + half the motion blur + a margin.
  - Nothing found, or the nearest blob cut by the window: the window grows ×2 and is searched again. This stops when the window covers the whole frame (camera B: the whole band), or when the next frame is already waiting (a `poll` on the video device). Then the frame counts as a miss and the new frame is taken.
- **5 consecutive misses → new-object detection.**
  - Camera B idles: no search, and the band sweeps so its background stays current.
  - Camera A searches whole frames (`-a` sets the most per second; "framerate to be determined").
  - A camera A blob becomes a candidate. Camera B gets its view ray (`line`) and puts its band on it. A camera B blob whose ray meets it, at the same 3D point in 2 frames in a row, starts the filter.
  - Misses are counted per camera, 5 in a row of either:
    - Camera B: 12.5 ms.
    - Camera A: 100 ms. Counting A on its own matters: without it, a track that only camera B still confirmed ran on with a drifting depth (seen in the simulation).

## Background that is not computed once (det3.h)
- **First learn:** whole frames (camera A, 25 frames), or the band sweep over every flicker phase (camera B, as in `aimcam_crop`).
- **Running average from then on**, per pixel, `bg += (frame − bg) / 2^shift`:
  - Pixels darker than their threshold update 16× more slowly. A dark thing that stops moving takes longer to fade in.
  - A box around the tracked object is left out entirely.
  - Camera A: 100 rows per frame, rate 2^-4.
  - Camera B: its band every frame, after the flicker scaling, rate 2^-7.
- **Thresholds** (bright mask, wall fill under the laser, the three threshold maps) are rebuilt from the running background in stripes (40 rows per frame for A, 16 for B). The stripes run in three stages that lag each other, so each row is computed once per cycle.
  - After a full cycle the result equals a full rebuild exactly (tested).
  - 40 rows at 1280×800 cost 0.13 ms on the PC, against 0.68 ms before the stages were split.

The laser's glow at the park position (open point 3 of the 2026-12-02 report) now fades out of the background instead of staying in it.

## Time: camera A on the Pi 4B's clock
Both cameras print `since_us`: the frame's timestamp minus the reference edge it belongs to. Camera B's frames give each edge's time on the Pi 4B. A camera A frame becomes:

    t_A = edge_B + since_A + a_offset_us − (expo_A − expo_B) / 2

- `a_offset_us` is −160 µs, the optical offset measured with `sync_check.py`.
- The last term assumes the global-shutter exposure ends at a fixed point before the frame timestamp, so the middle of a 10 ms exposure is 4.5 ms earlier than that of a 1 ms one. **This needs an optical check** (`sync_check.py` with different exposures on the two cameras). `--a-offset-us` corrects it.

## Filter
- **State:** position, speed and acceleration in 3D, white-jerk noise q = 1e10 mm²/s⁵ (the value tuned for `follow3d_crop`).
- **Measurements:** each blob is its own measurement: a view ray in normalised undistorted coordinates, at that frame's own time.
  - Camera B updates sideways every 2.5 ms.
  - Camera A fixes the depth every 20 ms.
  - Camera A's lines arrive ~8 ms after their exposure. The filter goes back to its saved state before such a measurement and applies the later ones again.
- **Depth anchor:** the first camera A blob after a start triangulates with camera B's ray at that same moment. This replaces a linear update, which could not fix a wrong start depth at close range: there, 60 mm of depth is ~110 px in camera A.
- **When it aims:** only while camera A has agreed within the last 2.5 of its frames, and while the position σ is small. After a wrong start this keeps the galvo still.

## Tests
- **det3.h is v3.** On 300 recorded 640×400 frames (`recordings/ball_20261202/A`) with the same background, det3 and `detect_ref.py` (version 3) give the same 2,149 blobs. The one frame flagged differs only in the order of two blobs.
- **slowcam replay** (`slowcam -P A/1280_221627.raw -f 6 -e 1000 -N 10 -I`): runs through all 346 frames. This recording is 6 fps at 1 ms, so it checks the code paths, not the tracking.
  - Timing on the PC: the whole-frame search 0.8 ms, a 120×120 window 4 µs, 100 rows of background update 34 µs. The Pi 3B is several times slower; time it there first.
- **Simulation** (`sim_dual.py`, 10 seeds, ball at 1.4–2.4 m, up to ~2 m/s; camera B 0.3 px noise, camera A 0.7 px; occlusion of 0.4 s; random distractors). Aim error at the moment the galvo shows the command:

  | | Across camera A's view ray (≈ the laser's miss) | Along it (depth) |
  |---|---|---|
  | Dual-rate, all 10 seeds | median 1.4–1.8 mm, p95 3.5–4.4 mm, max ≤ 9 mm | median 11–15 mm, p95 36–50 mm |
  | Same filter, both cameras at 400 fps | median 0.9 mm, p95 2.0 mm | median 5.4 mm, p95 17 mm |

  Depth costs about 2× because only camera A measures it, at 50 Hz. With a 165 mm baseline, 0.7 px is ~18 mm of depth at 2 m. Better camera A blob precision helps most: 0.35 px gives 7 mm median.

  Re-acquisition after the occlusion took 6–250 ms. It depends on how many wrong camera A candidates come first; each costs up to `--confirm-ms` (50).
- **Dry run** (`follow3d_dual.py` in WSL; fastcam replaced by a fake camera B on stdout, a fake camera A on UDP, both obeying the commands):
  - Acquisition, confirmation, depth anchor, loss at the occlusion and re-acquisition all happen in real time.
  - Camera A's rays are accepted in every tracking frame.
  - The fusion costs 0.22 ms per camera B frame on the PC (median, p99 0.4 ms). The Pi 4B will be slower; measure it there (`proc_us` in the log).

## How to run
From the Mac:
```
./tools/track/start_dual.sh
```
This stops leftovers, builds `fastcam` on the Pi 4B (`slowcam.sh` builds `slowcam`), starts the sync pulse, then camera A, then the tracker. Ctrl-C stops everything.

`follow3d_dual.py` options worth knowing:
- `--no-aim`: never move the galvo.
- `--lost-runs`: misses in a row before acquisition (5).
- `--a-offset-us`
- `--confirm-ms`
- `--q`, `--a-px`, `--b-px`: filter tuning.
- `-- -A`: fastcam rewrites the band every frame.
- `--no-jump-guard`, `--jump-guard`: the galvo flip-flop guard, see below.

Logs:
- `~/runs/follow3d_dual_*.csv`: one row per frame of either camera.
- `*_lines.txt`: both cameras' raw lines.
- `/tmp/slowcam.log` on the Pi 3B.

Offline:
```
python3 tools/track/sim_dual.py --seed 1
slowcam -P recordings/ball_20261202/A/1280_221627.raw -f 6 -e 1000 -N 10 -I    # build: gcc -O3 -Wall -pthread -o slowcam slowcam.c -lm
```

## Galvo flip-flop guard (follow3d_crop.py, follow3d_dual.py)
Seen on the rig: when a person steps into the frame, the aim can jump back and forth between two far-apart blobs from frame to frame. At 400 fps that drives the galvo with a large square wave of up to 200 Hz. That is the one load that can overheat the galvo: sustained large, fast moves heat the coil, and cheap driver boards usually have no power limit. A single big jump is harmless, so the trackers no longer ramp normal moves.

`tools/track/jump_guard.py` watches the requested aim, before any limit:
- A **big step** is a change of at least 1 V (largest axis) from one request to the next.
- A **reversal** is a big step pointing back against the previous big step, within 150 ms of it.
- **3 reversals within 150 ms** engage the guard. The aim has then gone there and back several times.
- While engaged, the galvo moves towards the request at **at most 100 V/s**, in a straight line. Flip-flopping between A and B becomes a small dither near one of them (0.25 V per frame at 400 fps), and a real move still crosses the whole 9 V range in 90 ms.
- It lets go **300 ms after the last reversal**.

It doesn't act on the first jump (no target → target), on a new object, or on a bounce: each is one big step, or at most one reversal. A real object moves the aim by about 0.1 V per frame (10 m/s at 2 m, 400 fps), far below 1 V. Simulated (2026-12-09): acquisition jump plus tracking, a 4 V sine at 3 Hz with noise, and 3 V jumps every 0.4 s were never touched. A flip-flop every frame was caught after 4 frames, and one every 3 frames after 12 frames. Target switches 6 V apart every 50 ms (a 10 Hz square wave) also engage it.

When it engages, the tracker prints `jump guard: ...`, and the end summary says how often and how long it was engaged. `--no-jump-guard` turns it off. `--jump-guard BIG,N,WIN,REL,SLEW` changes the numbers (default `1.0,3,150,300,100`: V, reversals, ms, ms, V/s).

## Open points, to check on the hardware
1. **Pi 3B timing for slowcam.** Copying the frame and the whole-frame search in acquisition: how many acquisition frames per second it manages, and how many frames it drops.
2. **The exposure-time model** (above): an optical check of camera A's 10 ms against camera B's 1 ms.
3. **Gain 64** was chosen from the 1280×800 recording scaled up: 30 % of the wall too dark, against 77 % at gain 16, and no saturation. Check the "too dark" percentage in slowcam's start line under the real lights.
4. **The galvo zero** uses camera A's spot at 10 ms (`spot 1`, whole frame) and the newest camera B frame that saw it. Untested; `--no-zero` falls back to the last good zero.
5. **Band policy:** compare the default with `-A` (band writes, `proc_us`, misses).
6. **Lost rule:** 5 camera B frames (12.5 ms) is short. If the flicker pattern (2 frames found, 2 missed) gets worse, try `--lost-runs`.
