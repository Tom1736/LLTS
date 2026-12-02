# Sensor bands and prediction in the tracker, 2026-12-02

The stereo tracker with a moving sensor window (band of rows) at 400 fps and a constant-acceleration predictor for the laser. A copy next to the working version: `aimcam_crop.c`, `follow3d_crop.py` and `aimcam3d_crop.sh` in `tools/track/`. `aimcam.c`, `follow3d.py` and `aimcam3d.sh` are unchanged, except that 1 ms exposure at gain 154 is now `aimcam`'s default. Test tools: `tools/crop/band_test.c` (band placement and timing) and `tools/dac/galvo_path.py` (moves the laser spot along a known path).

## Summary
- **The laser no longer falls behind a fast ball.** Before, the miss grew by ~23 ms × speed. With prediction it is flat at ~20 mm up to 2.5 m/s (probably the ball's radius: the spot lands on its surface, the object position is its centre).

  | Ball speed | Miss now, median | 1 ms run without prediction (2026-12-01) |
  |---|---|---|
  | 0.3–0.6 m/s | 20 mm | 29 mm |
  | 0.6–1.0 m/s | 20 mm | 36 mm |
  | 1.0–1.5 m/s | 20 mm | 37 mm |
  | 1.5–2.5 m/s | 21 mm | 60 mm |
  | > 2.5 m/s | 33 mm | 90 mm |
  | Fit: miss ≈ | 26 mm + speed × 7 ms | 20 mm + speed × 24.5 ms |

- **Latency**, from the frame's start (V4L2 timestamp) to the pair being ready on the Pi 4B: 1.9–2.3 ms median, against 8.0 ms at 100 fps. Total lead the aim needs: 5.2 ms median (4.5–8.1 ms, p5–p95), against ~18 ms before.
- **Prediction**: 5.2 ms ahead, the filter misses the ball's later measured position by 2.2 mm median, against 5.3 mm when aiming at the last measurement (above 1.5 m/s: 2.7 against 11.6 mm).
- **Weak point: camera A (Pi 3B) loses the ball much more often than camera B.** While it had a target, it saw a blob in 50–80 % of the frames, camera B in ~85–97 %. Only 66 % of the frames where both see a blob gave an agreeing pair (93 % in the old tracker). The cause isn't in the data (no blob sizes or images were logged); the diagnostics below were added for the next run.

## Hardware: the band in the 640x400 mode
The 2026-11-02 crop evaluation used 1280x800. Measured again in the 640x400 skipping mode on both Pis with `band_test.c` (`band_test [fps] [h] [jumps] [group_hold] [flicker_frames] [static] [vts_jumps]`):
- **Placement:** output row y is array row 8 + 2y (Y_OFF 4 rows, y_inc 2). A band of h rows from y0 is the array window 2·y0 … 2·y0 + 2h + 15, Y_OUTPUT_SIZE h. Pixel-exact (offset 0) at 8 positions and heights on both Pis.
- **Frame time** stays (VTS + 0.95) × 7.97 µs whatever the band; at VTS 313 it is 2501.5 µs (400 fps). The band height doesn't move the frame start; the readout ends h × 8 µs after it.
- **When a write takes effect:**
  - Without group hold: the new band shows from the next frame if the write ends up to ~250 µs after that frame's timestamp, otherwise one frame later. A write that straddles that point costs a frame (a half-updated window).
  - With group hold (0x3208: hold, burst, end, launch): no lost frames. The new band shows from the next frame if the launch ends ≥ 100 µs before that frame's timestamp, otherwise one frame later. The boundary is sharp to < 50 µs on both Pis. Four writes take 0.71–0.76 ms.
  - VTS follows the same rule: it sets the length of the frame the write lands in. A shorter VTS late in a frame never stalled the sensor (400 changes).
- **Starting a new group hold while the last launched one still waits for its frame boundary hangs the stream** (twice, after ~3000 frames). `aimcam_crop` never does that.
- **Lamp flicker:** at 1 ms exposure the lamp makes ±12 % at 100 Hz, a 4-frame cycle at 400 fps (46.8, 39.8, 37.7, 45.2 grey levels, repeating). The phase drifts against the frame clock over seconds. At 100 fps every frame sees the same phase, so this didn't show there.

## Implementation
`aimcam_crop.c` (camera, both Pis):
- Same detector as `aimcam -T -V 2`, run on the band's rows. A blob cut by the band edge isn't reported to `follow3d_crop`.
- **Band writes** come from a writer thread, so the 0.7 ms of I2C run while the frame is searched. The band for frame k+1 is requested right after frame k is dequeued, from the camera's own predictor, which already contains frame k−1. The thread notes which frame each write lands in (the schedule above), never ends a write within 60 µs of that boundary, and drops a request whose frame already has a write pending (otherwise every later write slipped a frame).
- **Frame sync:** `framesync.h`'s phase lock, steering VTS through the same writes.
- **Flicker:** each frame is scaled to the background's brightness (median ratio on a sparse grid, then a lookup table). The background is learned while the band sweeps the frame, until every row has 8 samples in each of the 4 flicker phases (~70 frames, 0.2 s).
- **Target:** a constant-acceleration Kalman filter per image axis (q = 1e9 px²/s⁵). The band covers the object's radius + 3σ of the prediction + motion blur + 10 px, 48–236 rows. While coasting it also covers the last measured position. After 25 ms without a measurement it searches again: 4 positions of 160 rows, chosen from the sync label, so both cameras look at the same rows.
- **Commands** (UDP, and from the UART on the Pi 3B): `bg`, `band Y0 H` / `band auto`, `sweep` / `track`, `hint U V R`, `line U1 V1 U2 V2 R`.
- **Test and diagnosis options:**
  - `-L`: the laser spot is the target (for tests with `galvo_path.py`)
  - `-s path`: save the background and thresholds
  - `-w dir`: save the band of frames where the target was in the band but not found
  - `-R dir [-N n]` (added in the evening): record raw bands to `dir/bands.bin` (every learning frame, every n-th frame while following, default 3, every 5n-th while searching); reader `tools/detect/bands.py`. First use: [detection-data-2026-12-02.md](detection-data-2026-12-02.md)

`follow3d_crop.py` (Pi 4B):
- **Pairing and matching:** frames are paired as before, at 400 fps, over the UART. Blobs are matched in plain floats (55 µs instead of 570 µs for numpy). Python needs 0.45 ms per pair without aiming, 1.2 ms with it.
- **3D filter:** constant-acceleration Kalman filter per axis, q = 1e10 mm²/s⁵, measurement error 1/1/3 mm (X/Y/depth). q was tuned on the 2026-12-01 runs and on this one; 1e9–3e10 are within 5 %.
- **Aim:** at the filter's position for `t_command + D + 0.5 × frame period`, where D is command → spot half-way in camera B's frame time. The offset between a frame's exposure and its timestamp cancels because objects and spot are timed the same way. The aim continues for up to 30 ms from the prediction alone.
- **Delay test at start:** camera B's band is fixed on the spot, the galvo makes 40 steps of 0.1 V (3 px) at random moments, and a ramp is fitted. Result: starts 0.24–0.30 ms after the command, rises in 1.10–1.25 ms, D = 0.84–0.86 ms in 5 runs, fit rms 0.02 of a step.
- **Hints:** the stereo match tells each camera which blob to follow. If both see blobs but nothing agrees for 25 ms, one camera gets the other's view ray as a line (the cameras take turns). With the laser spot as target, one such line resolved a camera locked on a lamp reflection; afterwards 99.9 % of pairs agreed.
- **Startup:** the zero runs with both cameras sweeping, then the background is relearned, then the delay test.

## Tests
- **Laser spot moved by the galvo** (`aimcam_crop -L` + `galvo_path.py`), counting only frames while it moved:

  | Path | Peak speed | Spot found, uncut | Band | Room to the band edge |
  |---|---|---|---|---|
  | Vertical sine, 1.0 V at 2 Hz | ~400 px/s | 100 % | 48 rows | min 11 px |
  | Vertical sine, 1.5 V at 5 Hz | ~1650 px/s (~3.5 m/s) | 100 % | 48 rows | min 10.5 px |
  | Circle, 1.5 V at 3 Hz | | 100 % | 48 rows | min 17.5 px |
  | Steps of 2 V (64 px in 10 ms) | | 79–85 % | | |

  The steps' losses are the spot finder calling the spot "too big" at one of the two positions (it lands on something there), not the band. Prediction one frame ahead: 0.27 px rms (2 Hz sine).
- **Pi 3B:** 0.7–0.95 ms per frame with a 48-row band, UART and UDP output on; 100 % in the 5 Hz sine; every write landed in the next frame; the sync stayed locked.
- **Whole pipeline, spot as the object, no aiming:**
  - 3,598 of 3,599 pairs agreed (ray gap 0.9 mm, epipolar error 1.0 px), both cameras on the target 100 %;
  - frame start → pair 1.94 ms median (p95 2.03 ms);
  - Python 0.45 ms per pair.
- **Ball, by hand, 142 s** (`~/runs/follow3d_crop_20261202_005444.csv` on the Pi 4B, not in git):
  - 5,746 pairs used; galvo moved 11,871 times (6,262 from the prediction alone);
  - 115 filter restarts, 239 outliers;
  - lead 5.2 ms median;
  - ray gap 0.93 mm and epipolar error 1.1 px in used pairs.

## Open
1. **Camera A's detection.** While A had a target it saw a blob in 50–80 % of frames, B in ~85–97 %.
   - In some stretches A sees the ball in two frames and misses it in the next two, while the ball is inside its band. That is the flicker period, and within 1-s windows A's detection depends on the flicker phase (median spread 16 %, B 6 %).
   - Most of the gap doesn't depend on the phase, though.
   - Next run: `follow3d_crop.py` now writes both cameras' frame lines (`--lines`, with every blob's size); camera A's log is in `/tmp` (`/dev/shm` is emptied when the last SSH session ends, which lost it this time). Run camera A with `-w /tmp/missA` (frames where it lost the ball inside its band) and `-s /tmp/bgA.pgm`.
   - Suspects: the ball's size near the 300 px minimum (a 40 mm ball at 0.77 m is ~480 px at 640x400), the dark background (72 % of the wall too dark to see a dark ball tonight, 55–58 % earlier), and flicker compensation with one gain per frame where the lamp's share of the light varies over the image (a per-pixel flicker map from the 4 phase backgrounds would fix that).
2. **Camera timing at 400 fps:** the stereo error grows with vertical speed as if the cameras were ~0.1–0.27 ms apart after the −160 µs correction. It doesn't depend on where the bands are. About 0.4 mm at 2 m/s; measure with `sync_check.py` at 400 fps.
3. **The laser's glow at the park position:** the background is learned with the laser at the centre, so its glow raises the learned brightness there. When the laser moves away, that area reads darker than the background and can look like a dark blob. The old tracker has the same weakness.
4. **Untested on the Pis** (they were off): the last changes (`-s`, `-w`, `--lines`, the `/tmp` log). Rebuild `aimcam_crop` on both Pis first.

## How to run
From the Mac, all in one (stops a tracker still running, starts the sync pulse, camera A, then the tracker; Ctrl-C stops it):
```
./tools/track/start_tracking.sh
```
By hand, after a reboot of the Pi 4B first the sync pulse (without it there are no pairs):
```
ssh -o HostName=192.168.1.88 pi4 'sudo ~/llts/tools/sync/pulse.sh'
```
Pi 3B:
```
~/llts/tools/track/aimcam3d_crop.sh 0 &
```
Stop it with `pkill -x aimcam_crop`; its log is `/tmp/aimcam3d_crop.log`.

Pi 4B:
```
cd ~/llts && python3 tools/track/follow3d_crop.py
```
Options:
- `--no-predict`: aim at the measurement, as `follow3d.py`
- `--lead-ms`: set D by hand
- `--delay-only`: zero, background and delay test only
- `-- -L`: track the laser spot (test mode)

Build on both Pis:
```
gcc -O3 -Wall -pthread -o aimcam_crop aimcam_crop.c -lm
```
