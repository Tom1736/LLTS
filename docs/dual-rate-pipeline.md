# Dual-rate pipeline (plan.md), 2026-12-08

Camera A runs at full resolution and switches between a fast band and slow whole frames; camera B is a fast camera that only reads a band of rows. Built from `plan.md`, next to the band tracker (`follow3d_crop.py`, `aimcam_crop.c`), which stays as it was. The detector is still v3 (same rules as `aimcam_crop` / `detect_ref.py`). Its background is no longer learned once: it keeps updating.

**Status (2026-12-10):** tested offline (replay of recorded frames, simulation, a dry run with fake cameras, the start-up adapters with synthetic laser spots). Deployed: acam and the tracker files are on the Pi 4B, fastcam and `fastcam.sh` on the Pi 3B, both built. Calibrated with the toggleable laser and a measured wall distance (`calib/galvo-2026-12-10b-fast`, the default; [calib/README.md](../calib/README.md#status-2026-12-10-second-calibration)). **Tracks a still hanging ball with the galvo and laser** (2026-12-10, see "Live runs" below): galvo zero and delay test pass, the track held 45 s without a loss, and with the galvo at the tracker's codes both cameras show the laser dot on the ball. The frame streaming used for other work is off when this pipeline runs. Settings for the Pis: camera B at 300 fps with 64-row search bands, camera A's fast mode capped at 400 fps (below).

**Layout (since 2026-12-08):** camera A (`acam`) runs on the **Pi 4B** under the tracker; camera B (`fastcam`) runs on the **Pi 4B's partner, the Pi 3B**, and sends its lines over the UART. "Camera A / B" are the roles in this pipeline. The stereo calibration keeps its own names: its camera A is the Pi 3B's camera (now camera B, fastcam), its camera B the Pi 4B's (now camera A, acam). `dual_core.Fusion(acam_cal="B", local="A")` holds that mapping; the filter and the galvo calibration stay in the calibration's camera A frame.

History, same day: camera A was first `slowcam.c` on the Pi 3B (whole 1280×800 frames, 10 ms, 50 fps), then `acam.c` on the Pi 3B, then moved to the faster Pi 4B with fastcam going to the Pi 3B. `slowcam.c` / `slowcam.sh` / `acam.sh` are gone; git has the first two.

| Part | Where | What it does |
|---|---|---|
| [`acam.c`](../tools/track/acam.c) | Pi 4B, camera A | The 1280×800 mode with two settings (below), switched by one group-hold write. Frames it has no time for are dropped. Not phase locked; the reference pulse timestamps its frames, and its frames give the Pi 4B's clock its reference edges. Started by `follow3d_dual.py`. |
| [`fastcam.c`](../tools/track/fastcam.c) | Pi 3B, camera B | A copy of `aimcam_crop.c`: a band of the 640×400 mode at 300 fps (`fastcam.sh`: `-f 300 -h 64`; `follow3d_dual.py --fps 300` must match), phase locked to the pulse. Search window in the band, idle mode, background that keeps updating. Lines over the UART and UDP. |
| [`det3.h`](../tools/track/det3.h) | both | Detector v3 at any resolution, on a window. The background keeps updating, and the thresholds are rebuilt a few rows per frame. |
| [`framesync.h`](../tools/track/framesync.h) | both | Frame lock (fastcam) and `fs_since_last_edge_ns` for a camera that only timestamps against the pulse (acam). |
| [`dual_core.py`](../tools/track/dual_core.py) | Pi 4B | Fusion: frame parser, the remote camera's frames on the Pi 4B's clock, a 3D EKF fed by each camera's ray at its own time, and the TRACK / ACQUIRE / CONFIRM modes. No hardware imports. |
| [`follow3d_dual.py`](../tools/track/follow3d_dual.py) | Pi 4B | Starts acam and reads its stdout; reads fastcam's lines (UART + UDP). Sends commands, aims the galvo, writes logs. The galvo zero, background relearn and delay test come from `follow3d_crop.py`, through adapters for this layout. |
| [`fastcam.sh`](../tools/track/fastcam.sh), [`start_dual.sh`](../tools/track/start_dual.sh) | Pi 3B, Mac | Build if needed and start. Both clean up as `start_tracking.sh` does. |
| [`sim_dual.py`](../tools/track/sim_dual.py) | anywhere | Offline test of the fusion in this layout: a simulated ball, both cameras' timing and modes, misses, distractors and an occlusion; prints the aim error and the fusion's CPU time. |

## Camera A's two settings (acam.c)
The sensor stays in its 1280×800 mode. Changing to the 640×400 mode would restart the stream, which costs far more than the 2 frames after which camera A switches. Window, output rows, frame length (VTS), exposure and gain go in one I2C burst under the sensor's group hold. The writer thread and its schedule (which frame each write lands in) are fastcam's.

| | FAST (following) | SLOW (re-search, acquisition) |
|---|---|---|
| Rows | a band around the prediction for the next 3 frames, 48–240 rows | the whole frame |
| Exposure | 1 ms (`-e`) | 3.1 ms in dual mode (`-E`), 9.75 ms standalone |
| Frame rate | the most 1 ms allows: VTS = max(exposure + 30, rows + 56) lines, so **~805 fps** for bands up to 99 rows, slower for taller bands (`-M` caps it) | 100 fps (`-f`) |
| Gain | 248 (`-g`, 15.5×) | 200 in dual mode (`-j`, 12.5×), 64 standalone |
| Search | window around its own filter's prediction, inside the band | window from the fusion's `pred` (or its own prediction), grown until it is the whole frame or the next frame is waiting |

Why not exactly what was asked:
- **1000 fps at 1 ms** can't be done: the exposure must end 30 lines (~240 µs) before the frame does, so 1 ms needs at least ~1.24 ms per frame. At 1000 fps the longest exposure would be ~0.76 ms.
- **100 fps at exactly 10 ms** can't be done for the same reason: 9.75 ms is the most. The 20 lines the frame lock needs as slack are not spent, because camera A is not phase locked: its frame period changes with the mode, and steering would cost an I2C write every frame. The fusion only needs each frame's time, which the pulse gives.

Switching rules:
- FAST, 2 frames in a row without the object (`-W`) → SLOW.
- SLOW finds it → FAST (band around it).
- `miss` keeps counting through the switch. After 2 + 5 misses (`-W` + `-x`) the target is dropped → acquisition.
- Acquisition (`acq` command, or no target) is SLOW with whole-frame searches (cmode 1). A `pred` from the fusion starts a target there.

Brightness:
- At 1 ms the wall is barely above black. In the 1280×800 recording (1 ms, gain 154) the wall's median is 4 levels above the black level of 16, and 77 % of the frame is less than 10 above black, too dark for the detector. Gain 248 makes it 64 %. So FAST will miss on the dim parts of the wall; SLOW is there for that.
- SLOW is 2.5× brighter (about 30 % too dark, from the same recording scaled). One running background at SLOW's brightness serves both: each frame is scaled to it around the black level by its measured brightness, the median of (p − black) / (bg − black) on a sparse grid. This also takes out the lamps' 100 Hz flicker (±12 % at 1 ms). FAST frames are noisier after the scaling.
- **Settling:** the schedule knows which frame a write lands in, but not whether the first frame after a switch got the old or new exposure. A frame whose brightness is more than 35 % off what its settings should give is not searched (`flag` 2).

Unmeasured in this mode (taken from the 640×400 mode, see Deployment): the band's array window (default window's first row + y0 … + h + 15) and the 56 blanking lines a band frame needs.

## How plan.md maps onto it
- **One camera slow, the other at maximum speed.** Camera B is always the fast one. Camera A is fast too while it follows (FAST), and slow only to find the object again (SLOW).
- **The fast camera's crops are recomputed "whenever possible / necessary".** Both cameras compute the band after every frame. The default rewrites it only when the target would leave it; fastcam's `-A` rewrites it every frame. At ~805 fps a write (~0.7 ms of I2C) usually lands 2 frames later, so camera A's band covers the predictions for the next 3 frames.
- **The slow camera doesn't crop and discards extra frames.** SLOW reads whole frames. When frames queue up, only the newest is searched; `drops` in the frame line counts the rest.
- **Small search window, second-order Taylor step, grown until the next frame arrives.** Both cameras: centre = the predicted position for this frame; half-size = radius + 3σ + half the motion blur + a margin. Nothing found, or the nearest blob cut by the window: the window grows ×2 and is searched again, until it covers the whole frame (in a band: the whole band) or the next frame is waiting. Then the frame counts as a miss.
- **5 consecutive misses → new-object detection.**
  - Camera B: 5 frames in a row (12.5 ms).
  - Camera A: by time, 60 ms without an accepted measurement (`--a-lost-ms`). Its frames come at ~805 or 100 fps, so a frame count means nothing.
  - In acquisition, camera B idles (its band sweeps so its background stays current) and camera A searches whole SLOW frames (`-a` sets the most per second). A camera A blob is a candidate. Camera B gets its view ray (`line`) and puts its band on it. A camera B blob whose ray meets it, at the same 3D point in 2 frames in a row, starts the filter.

## Background that is not computed once (det3.h)
- **First learn:** camera A, the first 25 SLOW frames; camera B, the band sweep over every flicker phase (as in `aimcam_crop`).
- **Running average from then on**, per pixel, `bg += (frame − bg) / 2^shift`:
  - Pixels darker than their threshold update 16× more slowly. A dark thing that stops moving takes longer to fade in.
  - A box around the tracked object is left out entirely.
  - Camera A: 100 rows per SLOW frame, and the band of every 16th FAST frame, rate 2^-4.
  - Camera B: its band every frame, after the flicker scaling, rate 2^-7.
- **Thresholds** are rebuilt from the running background in stripes (camera A 40 rows per SLOW frame and per updating FAST frame, camera B 16 per frame). After a full cycle the result equals a full rebuild exactly (tested).

## Time
Everything is on the Pi 4B's clock, in the convention of a 1 ms exposure's timestamp: a frame of exposure e counts at timestamp − (e − 1 ms) / 2, so frames of any exposure compare by their middle of exposure. The global-shutter exposure does end at a fixed point before the timestamp: checked optically on 2026-12-15 (9.75 ms frames within ~15 µs of the model, bands of 64–240 rows alike). e is the exposure the frame really had: after an exposure increase (FAST → SLOW) the first frame still has the old 1 ms one, and acam reports it so.

The Pi 3B's frames (fastcam) come onto this clock through the shared 10 Hz pulse. Both cameras print `since_us` (frame timestamp minus a reference edge) and that edge's realtime; acam's frames give each edge's time on the Pi 4B:

    t_fastcam = edge_on_Pi4B + since_fastcam + remote_offset_us

`remote_offset_us` is 0 (`--remote-offset-us`): measured optically with `timing_check.py` on 2026-12-15, +5 to +18 µs, within its noise. The −100 µs and the 1.9 ms SLOW correction of 2026-12-14 were artefacts of the test (see "Checks and fixes, 2026-12-15"). A camera B frame needs only the pulse reference to be mapped, not fastcam's phase lock.

## Filter
- **State:** position, speed and acceleration in 3D (the calibration's camera A frame), white-jerk noise q = 1e9 mm²/s⁵ (2026-12-16).
- **Measurements:** each blob is its own measurement: a view ray in normalised undistorted coordinates, at that frame's own time. Camera A every ~1.25 ms in FAST (10 ms in SLOW); camera B every 2.5 ms, its lines ~2 ms late over the UART. A late measurement makes the filter go back to its saved state before it and apply the later ones again.
- **Why the miss is small:** the cameras sit 165 mm apart, so one camera's horizontal measurement mixes sideways position and depth. A depth error of d turns into about d × 165 / distance of sideways miss (~1/11 at 1.9 m). Vertical needs no depth. With both cameras fast, the depth is pinned well.
- **Depth anchor:** the first camera A blob after a start triangulates with camera B's ray at that same moment.
- **Camera A steering:** camera A finds its own way in FAST. It gets a `pred` (the filter projected into camera A at its next frame, with a 3σ window) when it missed, when it is in SLOW, or when it follows something other than the blob the filter took; at most one per 4 ms.
- **Aim timing.** The minimum interval between attempts is 1 ms (`--aim-us 1000`). Both cameras must have agreed within 25 ms of the predicted command time and each track must pass the size check. Normal acquisition also waits for the position uncertainty to settle.

## Laser switch (GPIO 26)
Since 2026-12-10 the laser is switched by GPIO 26 on the Pi 4B (header pin 37, high = on; [hardware-setup.md](hardware-setup.md)). `follow3d_dual.py` drives it (`--laser-gpio`, through `gp8403.Marker` like `tools/dac/laser_blink.py`):
- **Off** from the start, during acquisition and confirmation, during the background re-learn (so the spot doesn't end up in the background), and with `--no-aim` the whole time.
- **On** for the galvo zero and the delay test at start (both need the spot), and while something is tracked: TRACK, the filter ready (`Fusion.ready`) and the galvo aiming at it. It switches on after 2 aims in a row, so the galvo has reached the object before the beam shows.
- **Off at once** when that stops: checked on every frame (up to ~1,200 a second), so a lost track, a track that is no longer ready, or coasting past `COAST_US` turns it off within a frame.
- **On exit** (Ctrl-C, SIGTERM, an error): off first, and the pin goes back to an input. If the tracker is killed outright (SIGKILL), `start_dual.sh` forces the pin low with `pinctrl` (or `raspi-gpio`) whenever it stops the Pi 4B's programs, at start and at the end.
- The end-of-run summary says how often it was switched on and for how long in all.
- **`--laser-always-on`, the default since 2026-12-14** (`--laser-switched` for the rules above): on from the start until the program ends, whatever the tracker does (acquisition, the background re-learn, a lost track, `--no-aim`); only the exit turns it off. Needs `--laser-gpio` ≥ 0.
- **The dot and the background (`-K`, acam and fastcam):** a dot that sits still on the wall used to soak into the running background, and when it moved on, the spot it left was darker than the background there: a round dark "ghost" blob in both cameras at a real 3D point, which acquisition would confirm and track. Simulated (det3, wall 40, dot dwelling 200 frames, then moved): a ghost in all 300 frames after the move. With `-K`, pixels more than 1.5× their background above black (+20) are left out of the running average, and after each learn small blobs (≤ 2·12·S+1 px across, peak ≥ 200) that are that much brighter than the grey opening are cut out of the background: no ghost in the same simulation. On the rig (2026-12-14, galvo at 5/5 V): with the laser on acam cut out one blob (the dot, at 476,324), with it off none. `follow3d_dual.py` passes `-K` to acam when the laser is always on; `start_dual.sh` starts fastcam with `-K`. `start_tracking.sh` (`follow3d_crop.py`) switches the laser on for its whole run too, but `aimcam_crop` has no `-K`.

## Tests
- **det3.h is v3.** On 300 recorded 640×400 frames with the same background, det3 and `detect_ref.py` (version 3) give the same 2,149 blobs.
- **acam replay** (`acam -P A/1280_221627.raw -I -N 10`): all 346 frames; the switching works (FAST → 2 misses → SLOW → found → FAST). The recording is 6 fps, so this checks code paths, not tracking. Cost per frame on the PC (WSL): FAST found without growing the window 0.11 ms median; FAST overall 0.32 ms (windows grow a lot at 6 fps); SLOW whole-frame search 1.2 ms. A FAST frame lasts 1.24 ms, a SLOW one 10 ms; the Pi 4B is a few times slower than the PC.
- **Simulation** (`sim_dual.py`, this layout, 10 seeds each, ball at 1.4–2.4 m, up to ~2 m/s; camera B 0.3 px noise, camera A 0.7 px; occlusion of 0.4 s; random distractors). Aim error at the moment the galvo shows the command:

  | | Across the view ray (≈ the laser's miss) | Along it (depth) |
  |---|---|---|
  | Camera A misses 5 % of FAST frames | median 0.83–0.86 mm, p95 1.8–1.9 mm, max ≤ 9.4 mm | median 4.4–5.2 mm, p95 15–18 mm |
  | Camera A misses 30 % of FAST frames (dim wall) | median 0.92–1.03 mm, p95 2.2–2.3 mm, max ≤ 7.5 mm | median 5.8–6.7 mm, p95 21–25 mm |
  | Before: camera A 50 fps, 10 ms whole frames | median 1.4–1.8 mm, p95 3.5–4.4 mm | median 11–15 mm |
  | Both cameras at 400 fps, 1 ms (same filter) | median 0.99 mm, p95 2.2 mm | median 5.7 mm |

  The largest depth error (117 mm, one seed) is two aim samples 24 ms after the first start, while the depth was still settling; across the ray they were under 7 mm. The fusion takes 6–10 % of one PC core (~720 camera A and 400 camera B lines per second).
- **Dry run** (`follow3d_dual.py` in WSL with `--no-aim`; acam replaced by a fake camera A on stdout, fastcam by a fake camera B on UDP with its own clock, both switching modes and obeying the commands): in 8 s it took 5,864 camera A and 3,201 camera B lines in real time. Acquisition, confirmation, depth anchor, tracking, loss at the occlusion and re-acquisition all happened. 88 camera B frames at the start came before the first reference edge and were skipped.
- **Laser switch** (the dry run with aiming on: a fake galvo and a fake GPIO that records each switch with the tracker's state): on 0.85 s after the start once the track was ready, off the moment the track was lost (occlusion), on again after the re-acquisition, off and the pin released at the end; never on outside a ready track.
- **Start-up adapters** (synthetic lines with laser spots): the zero's view pairs acam's spot (converted to 640×400 units, timed at the start of its exposure) with fastcam's newest spot after it, on the Pi 4B's clock; the delay test's capture collects fastcam's frames with the remote clock removed. The zero and the delay test themselves need the galvo and were not run.

## Deployment
**Before the first run** (steps 1–3 done on 2026-12-10; the sync wire to the Pi 3B had to be reconnected first):
1. **Calibrate the rig again.** The current calibration no longer fits: the Pi 4B's camera tilted about 3° and its picture is soft ([calib/README.md, status 2026-12-07](../calib/README.md#status-2026-12-07)). That camera is now camera A, the precise full-resolution one, so clean its lens and add strain relief to its ribbon first, then follow "Making a new calibration" there. Then pass `--calib calib/galvo-<date>-fast` (or make it the default in `follow3d_dual.py`), and copy `calib/` to the Pi 4B. If the Pi 4B's camera stays soft, consider swapping the roles back so the full-resolution program uses the sharper camera: the fusion takes the mapping as arguments (`acam_cal`, `local`), but the wrapper's stream / zero / delay-test adapters and the start scripts are written for this layout and would need changing again.
2. **Copy the code to both Pis** (`~/llts`, as usual): the Pi 4B needs `tools/track/` (`acam.c`, `det3.h`, `framesync.h`, `spot.h`, `dual_core.py`, `follow3d_dual.py`, `follow3d_crop.py`) and `tools/stereo`, `tools/dac`, `calib`; the Pi 3B needs `tools/track/` (`fastcam.c`, `fastcam.sh`, `det3.h`, `framesync.h`, `spot.h`). `fastcam.sh` and `start_dual.sh` must be executable (`git add --chmod=+x` when committing).
3. **Stop the frame streaming** on both Pis (it uses the cameras and the CPU).

**First run, step by step** (from the Mac):
1. `./tools/track/start_dual.sh --no-aim` (no galvo, laser off throughout): builds acam on the Pi 4B and fastcam on the Pi 3B, starts the pulse, fastcam, then the tracker with acam.
2. Read acam's start lines in the tracker's output (`A # ...`):
   - `sensor window: rows …`: expect 0..815 (otherwise the band rows are off by the difference).
   - `too dark`: the share of the frame the detector can't use, at SLOW's brightness.
   - every 2 s: FAST and SLOW frames, `discarded`, `proc` (FAST must stay well under 1240 µs), switches to SLOW, writes (`k+1`, `k+2`, …), `unknown settings` and `settling` frames.
3. **Band test in the 1280×800 mode** (as `tools/crop/band_test.c` did for the 640×400 mode): check that a band from y0 with h rows shows rows y0 … y0 + h, and that 56 blanking lines are enough. Until then, trust FAST's band rows only roughly.
4. With the ball: the summary line at the end (`frames A … B … (not on this clock …)`, `used`, `lost`), and `/tmp/fastcam.log` on the Pi 3B.
5. Then with the galvo: `./tools/track/start_dual.sh` runs the zero (acam's spot in SLOW frames at 9.75 ms and gain 64, fastcam's in its sweeping band) and the delay test (on fastcam, timestamps mapped to the Pi 4B). If the zero fails, `--no-zero` uses the last good zero.

**Options worth knowing** (`follow3d_dual.py`, passed through `start_dual.sh`):
- `--no-aim`, `--calib`, `--laser-gpio` (26; −1 = don't switch), `--laser-always-on`, `--aim-us` (1000), `--hold` (0.5), `--fixed-hold`, `--fast-aim`, `--lost-runs` (20 camera B frames; 5 until 2026-12-15), `--a-lost-ms` (60), `--remote-offset-us` (0, measured 2026-12-15), `--confirm-ms`, `--q`, `--a-px`, `--b-px`, `--no-jump-guard` / `--jump-guard` (the galvo flip-flop guard, below). `--zero-required` now only matters for `--startup zero`; a failed recal always stops.
- acam options after `--`: `-W` misses to SLOW (2), `-x` SLOW misses to drop (5), `-g` / `-j` gains (248 / 200 in dual mode), `-M` FAST frame-rate cap, `-Y` tallest band (240).
- fastcam options: append to `fastcam.sh`'s command line on the Pi 3B (`-A`: rewrite the band every frame).

**Logs:** `~/runs/follow3d_dual_*.csv` (one row per frame of either camera), `*_lines.txt` (both cameras' raw lines), `/tmp/fastcam.log` on the Pi 3B ("#" lines only).

**Snapshots** (since 2026-12-15): `--snap` makes acam save the raw rows of the frames it searches, each with its frame line, and its background after each learn and every 2 s, to `~/runs/follow3d_dual_*_acam.snap` (`--snap FILE` elsewhere; acam `-O FILE`). `--snap-mbps` (24, acam `-o`) caps the rate: the Pi 4B's SD card writes ~28 MB/s, so in tracking about every third band is saved and in acquisition every fourth whole frame; frames over the budget, or while the writer is more than its 192 MB RAM ring behind, are skipped, never waited for. The copy comes after the frame line has gone out (measured: whole SLOW frames +0.1 ms per frame). Not in `/dev/shm`: systemd removes a user's files there when their last ssh session closes. Look at them on the PC with [`snap_view.py`](../tools/track/snap_view.py): without options a summary; `--png DIR --csv <the run's csv> --only gated --crop 320` draws the frames whose blob the tracker gated out, the frame as the detector sees it next to its darkness against the background, with the search window, the blobs, acam's target and the tracker's prediction.


**Offline:**
```
python3 tools/track/replay_dual.py ~/runs/follow3d_dual_<time> --calib calib/A --calib calib/B   # a run's lines through the fusion
gcc -O2 -Wall -o det3_snap det3_snap.c -lm && ./det3_snap -c 6 <run>_acam.snap > out.txt     # det3 on a run's snapshots
python3 tools/track/sim_dual.py --seed 1 [--a-miss 0.3]
acam -P recordings/ball_20261202/A/1280_221627.raw -I -N 10    # build: gcc -O3 -Wall -pthread -o acam acam.c -lm
```

## Live runs (2026-12-10)

### First live run (`--no-aim`)

The first run confirmed nothing: fastcam had died at start on the Pi 3B (`det3 alloc: Cannot allocate memory`), so the tracker got no camera B frames and sat in CONFIRM with acam's first candidate. Fixed:

- **Memory lock:** fastcam and acam call `mlockall` only as root. As a normal user `MCL_FUTURE` succeeded under the 8 MB `RLIMIT_MEMLOCK` and then made the background learn's 4 MB allocation fail.
- **fastcam on the Pi 3B is slower:** each band row costs ~15-20 us there (copy out of the camera buffer plus the running background), on top of ~1 ms per frame. Idle mode swept 200-row bands (4.6 ms a frame), so ~65% of frames were dropped and the frame sync lost its lock, which left camera B's frames off the Pi 4B's clock. Idle now sweeps `-y`-row bands (48, 9 positions) and acam's view-ray hint is at least `-y` rows instead of 160. Measured: idle 1.6 ms a frame, no drops, locked; a 48-row band while following ~1.7-1.9 ms.
- **CONFIRM timeout** now also runs on camera A frames, so a silent camera B can't hold it forever.
- **`fastcam.sh`** logs every line that isn't a frame line, so errors show in `/tmp/fastcam.log`.

Second run (unattended, nothing moving): camera A 100 fps acquisition, camera B 400 fps locked and mapped, no candidates. A run with the object moving is next.

Third run: a ball hanging still on a string in front of the wall was never tracked. Both detectors find objects darker than the learned background, and the ball hung there while the background was learned, so it is part of the background; a still object would also fade into the running background within seconds. Recorded with the tracker's exposures (both cameras, 15 fps, 40 s): the ball is 54 px dark in camera B (minimum 12) and 192 px in camera A (minimum 48), so it is found as soon as it moves away from where it was learned. Camera A's candidates in that run were other things moving (many at u > 1200, which camera B can't see: that part of camera A's view lies beyond camera B's right edge).

The same recording shows the stereo calibration's depth is about 2x too far: the laser spot on the wall (~2.1 m) and the ball triangulate to 4.8 m and 4.4 m, ray gap 35-40 mm. The 640x400 mode maps onto the full frame exactly (u_full = 2u + 0.5, checked to 0.5 px), so this is the provisional stereo: yaw is the CAD value and both cameras use the Pi Zero's intrinsics; at 0.53 m (November) that was close enough, at 2.1 m a ~2.4 deg yaw error doubles the depth. Confirmation still works (the gate scales with depth), and on the wall plane the galvo fit absorbs it, but aiming at objects off the wall is off. Needs yaw fitted against a measured distance, or the checkerboard steps.

### Still objects, and the second calibration

A still object that is in view while the background is learned is part of the background and is never found (and one that stays still fades into the running background). Both camera programs now take small, round, dark blobs out of each newly learned background (`det3_fill_static` in det3.h; `-Z` turns it off): the grey closing of the background (square, half size 12 S px, van Herk / Gil-Werman so its cost doesn't depend on the size) is the wall without them; a component dark against it by the detector's rule is filled from the closing if it has the detector's minimum size up to D3_NMAX, a bounding box aspect <= 1.6, fills >= 55 % of it and lies on a wall >= 30 above black. In this scene that is exactly the hanging ball in both cameras (the weight at the end of the string, the cables and the dim sofa and corner are left alone); replayed recordings then detect it in every frame (camera A ~190 px, camera B 52-60 px). A round dark thing that is part of the scene would be found too: it would be confirmed and tracked like the ball.

Then, in order, what stopped tracking and what changed:

- **Camera B never searched for camera A's candidates.** `follow3d_dual.py` sends "sweep" to fastcam for the galvo zero; "idle", "line" and "hint" didn't end it, so the band at camera A's view ray was never searched and no candidate could be confirmed. They end it now. (The dry runs' fake cameras ignored commands.)
- **Camera B at 300 fps.** Following the ball, fastcam's band is 50-69 rows at ~1.8-2.1 ms a frame on the Pi 3B: at 400 fps (2.5 ms) it dropped frames and its pulse lock flapped. At 300 fps: no drops, locked. `-N` (raw recording interval) now defaults to a value that is not a multiple of the flicker phases (3 at 300 fps).
- **Search bands of 64 rows on the Pi 3B** (`fastcam.sh -h 64`, default 160): in "sweep" (galvo zero) the 160-row band took ~6 ms a frame, 80 % of frames were dropped and the lock lost, so the zero and the delay test saw no spot in camera B.
- **The Python fusion on the Pi 4B was at its limit.** ~760 camera A lines a second (fast mode) plus 300 of camera B, each camera B frame replaying the camera A updates since its time: ~100 % of a core. A short stall (the Pi 3B's undervoltage, below) left both cameras' lines 150-300 ms behind for the rest of the run. Now: camera A's fast mode is capped at 400 fps (`--a-max-fps`, acam `-M`), and camera B frames more than 25 ms behind the filter (or older than its history) count as neither measurement nor miss. Measured: python 72 % and acam 25 % of a core; lines arrive 1.4 ms (A) and 3.2 ms (B) after their frame.
- **Camera B silent:** the track now ends after 60 ms without an accepted camera B measurement (`b_lost_us`). Before, when fastcam stopped, the track went on with camera A alone and its depth ran off to 143 m.
- **The laser stayed on after Ctrl-C** once: the signal arrived during the clean-up and interrupted it before the laser was off. The clean-up now ignores further SIGINT/SIGTERM, and the laser's close writes low unconditionally. With `--no-aim` the tracker now also holds the pin low (before, it left it as it was).
- **The Pi 3B reports undervoltage** (`dmesg`: "Undervoltage detected!", 35 times in ~2.5 h; `vcgencmd get_throttled` 0x50000). Each time its CPU slows and fastcam falls behind for a moment (proc 1.8 -> 3.5 ms, frames dropped, lock lost). Needs a better power supply or cable.
- **Stereo depth:** recalibrated with the measured distance (2.8 m): the ball is at 2.62 m with rays meeting within 0.3 mm (with the CAD yaw: 4.4 m).

Run with aiming (45 s, ball still): zero accepted (2.5 mrad median after), delay test D = 0.73 ms, one candidate, confirmed at 2.61 m, no loss, 9488 galvo moves, laser on 43.7 s in all, off and the galvo parked afterwards. During it, fastcam's laser-spot finder reported a spot 32 px left of the ball, in the ball's row; a still check at the same galvo codes (room lights on by then) shows the dot on the ball in both cameras, so that was probably light reflected from the glossy ball onto the dark wall.

## Checks and fixes, 2026-12-14 (night)
After a run where fast throws were lost after ~0.3 s (93 tracks, `~/runs/follow3d_dual_20261214_225721.csv` on the Pi 4B): 36 of 61 losses were camera B blobs the filter **rejected** (NIS climbing 17 → 300 over a few frames), 25 were frames without a blob, and camera A's blobs were gated out 23 % of the time. The cameras disagreed; these were checked one by one with the laser dot (always on now):

- **Camera A's band rows: correct.** `acam -T h` (new: 3 SLOW frames, then 7 FAST bands of h rows around the dot at offsets 0, ±16, ±32) puts the dot in the band frames within ±0.1 px of its row in the whole frames. Only a dot cut by the band edge is pulled (±2 px); the tracker's band margins keep the object off the edge. Deployment step 3 / open point 2 is done.
- **Camera B frames dropped "not on this clock": fixed.** 16 % of camera B's frames (43,553) were thrown away: every 100 ms camera B's frames name the new pulse edge ~1–20 ms before camera A's next frame reports it. `ClockMap` now extrapolates an edge it hasn't seen yet from the newest known one by whole pulse periods (hardware PWM, period measured: 99,998.7 µs). Replayed on that run's lines: all those frames are mapped, within ±2 µs of the time they get once the edge is known. Test run after the fix: 0 unmapped.
- **Timing, measured optically** (`timing_check.py`, new: the galvo moves the dot on a 2 Hz horizontal sine, ±0.6 V on DAC ch1, and each camera's dot column is fitted with a sine; the phase difference is a time difference; 4 runs, camera A bands of 64, 160, 240 rows):
  - camera B against camera A's FAST frames, with no offset: +120, +140, +72, +42 µs. `--remote-offset-us` is now **−100** (was −160; the −160 was close after all).
  - **camera A's SLOW frames (9.75 ms) were timed 1.73–2.05 ms too early** by the "middle of exposure" model (`timestamp − (e − 1 ms)/2`). At 5 m/s that is ~10 mm, and SLOW frames are exactly the ones that start a track (candidate, depth anchor) and find it again after FAST misses. `dual_core.expo_shift()` now adds 1.9 ms back to frames exposed longer than 5 ms (`SLOW_FIX_US`); `sim_dual.py` uses the same model.
- **Per-frame innovation logged:** the CSV has two new columns, `pred_u, pred_v`: where the filter put the object in that camera's pixels before that frame's update (A 1280×800, B 640×400). Blob (`u, v`) minus prediction shows which camera is off, by how much, and whether it grows with speed (timing) or with position in the image (calibration).
- **Candidates that keep failing:** 301 of 394 candidates in that run were never confirmed, mostly the same spots on camera A's right and top edges (camera A cells u ≥ 1120: 212 failed, 34 confirmed). A geometric test ("can camera B see this ray at all?") doesn't separate them: from 0.3 m out almost every camera A ray crosses camera B's frame. Instead a spot that fails again within a minute is now skipped for 2, 4, … up to 32 s (was always 1 s).

Not done here: the board calibration (needs the tablet), lighting (camera B can't see 40–46 % of its frame at 1 ms), filter tuning (after the calibration).

## Checks and fixes, 2026-12-15
Sync and frame times, checked in every camera mode the pipeline uses.

- **Sync chain (no laser): fine.** Recordings of both cameras' frame lines (fastcam at 100, 200, 300 fps, acam SLOW at 100 fps): fastcam locked to ±10 µs (p1–p99) at 100–300 fps, no lost frames; both Pis label every pulse edge the same way (their realtimes agree to 0.1–0.4 ms of the 50 ms window); `ClockMap` puts camera B's frames on camera A's edges within 2 µs (extrapolated edges within 12 µs).
- **The test itself was biased: fixed.** `timing_check.py` moved the galvo from its frame-event loop, so the dot was updated every ~1.2 ms while camera A ran FAST bands but only every ~3 ms during its SLOW frames: the dot's lag behind the sine depended on camera A's mode and band height, and comparing frame subsets picked that up as 250–400 µs "offsets". The sine now runs in its own process at a fixed 0.5 ms update. It also fits subsets separately (mode, settling flag, position after a switch; the flag filter never worked before: it read a column name that doesn't exist), compares every subset against camera B's dot path itself (no sine model, so the galvo's own dynamics don't enter; residual ~0.07 px), and has `--acam`, `--centre` and `--save`. Note: galvo DAC ch0 now moves the dot vertically in both cameras; the test needs `--axis 1`.
- **The first SLOW frame after FAST has the old 1 ms exposure** (an exposure increase lands one frame late; a decrease, SLOW → FAST, lands at once). acam's `expo_us` now reports the exposure a frame really had. That frame and the real 9.75 ms ones, averaged, were the 1.9 ms "SLOW correction" of 2026-12-14.
- **Results** (5 runs, camera A bands of 64, 96, 160, 240 rows): later SLOW frames 4375–4413 µs before FAST, against the model's 4379; the first SLOW frame −27 to −54 µs from FAST; the first FAST frames after SLOW within ±30 µs; camera B +5 to +18 µs (−20 in one run). So `SLOW_FIX_US` is 0 and `--remote-offset-us` is 0.
- **Camera B frames need only the pulse reference: fixed.** `ClockMap` dropped every frame fastcam didn't mark `locked`. A frame's `since_us` is right whatever its phase error. At 400 fps, where fastcam's lock swings around its 50 µs limit, that was 21 % of camera B's frames; also any moment the Pi 3B's undervoltage costs the lock.
- **fastcam at 400 fps is over budget on the Pi 3B:** ~2.5 ms of processing per 2.5 ms frame, so band writes land 2–3 frames late and the lock oscillates ±60 µs. Its default `-f` is now 300 (fastcam.sh always passed 300).
- **acam/fastcam "stream hung" at slow frame rates: fixed.** The watchdog fired on 0.5 s since the last dequeue, which our own background-learn finish (~0.6 s with a still dark blob, e.g. at `-f 75` or slower) reached with frames waiting. It now needs no frame waiting as well. (At `-f 50` the default longest exposure, 19.75 ms, overexposes: use `-E 9750`.)
- **Open: the brightness check flags most FAST frames.** At the pipeline's gains (FAST 248, SLOW 64; `timing_check.py --centre 6.5 6.5`, where camera A's SLOW frames see the dot at gain 64) 85 % of FAST frames were flagged as settling: acam expects FAST at 0.40 of SLOW's brightness, they measure 0.47 or (mostly) 0.75. 100 Hz lamp flicker explains part of the spread (±10 %), not the level. In tracking, flagged frames aren't searched. Likely causes: the black level at gain 248 (the dim wall is only a few levels above it) or a gain that isn't linear in the register. To check on the next tracking run (`settling` in acam's 2 s line); a fix would learn the FAST/SLOW brightness ratio from the frames instead of computing it.

## Detection checked with snapshots, 2026-12-15 (evening)
A run with `--snap` and the ball on its string (`recordings/track_20261215_211135`, not in git): tracking held 50 ms on median, 159 tracks in 48 s, lost every time either by 5 camera B frames without the ball (128) or 60 ms without camera A (31). Camera A's FAST frames were used in 9 % of the frames while tracking, gated out in 42 %.

- **Camera A detected the ball; the geometry was off.** In the snapshots, the gated blobs are the ball. Triangulated with camera B's ball blob, the rays missed each other by 18 mm, with a constant ~38 px vertical offset everywhere in the picture and at every depth, in SLOW and FAST frames alike, and the same for the laser dot in the day's timing_check.py recordings (20.7 mm). Neither the 12-14 nor the 12-10b stereo fits; a camera has tilted ~2° since 12-14. Refitting the stereo's pitch/roll (yaw kept) gives 0.2 mm (dot) and 1.6 mm (ball): `calib/galvo-2026-12-15-fast`, now the default. In a replay of the run (`replay_dual.py`), camera A's frames used while tracking went from 16 % to 40 % and losses for lack of camera A from 31 to 9. Depth still rests on the 12-10b yaw: the dot came out at ~0.57 m; if the wall is still 2.8 m away, yaw is off too (aiming, not tracking, suffers).
- **Camera B lost the ball in short stretches** (its band elsewhere, its own target gone: half its misses had the prediction outside its window), and 5 such frames (17 ms) ended a track while camera A still had the ball. `--lost-runs` is 20 now (67 ms, like `--a-lost-ms` 60): in the replay tracks held twice as long. The replay can't show more, since the recorded cameras went back to searching after each loss.
- **Camera A's misses while tracking** (282 frames with snapshots, classified on the pixels): 148 not searched as "settling", 63 ball blob cut, 42 ball outside the band, 27 no prediction yet, 2 too big. Fixed:
  - Settling (acam.c): the first band after a whole frame still had the whole frame's 9.75 ms exposure and gain (brightness 0.99 of SLOW, 10 ms after it); a band frame bright by flicker (0.56 against 0.40) was over the old ±35 % too. Now a frame whose brightness matches the previous frame's settings is searched and timed with the previous exposure; the limit is halfway (in log) between the two settings, a factor 1.59. Only frames that fit neither are skipped. The 2 s line counts both.
  - Cut by the string (det3.h, both cameras): a blob touching the window's or band's edge counted as cut, and cut blobs are skipped until the whole band is searched; the string the ball hangs on (and its shadow) reached the edge in 25 of the 63. A blob now counts as cut only if it touches an edge along more than 6 px (x S; `cut_thin`); a ball over an edge by one row touches it along ~13 px at r = 20. On the run's snapshots (`det3_snap.c`): 64 more frames with a ball-sized blob near the prediction (757 tracking frames with snapshots); where both rules find blobs, positions match the live run to 0.04 px.

- **A lost exposure/gain write stopped acquisition for good** (run `follow3d_dual_20261215_213418`, with the fixes above: tracking held for most of 36–39 s). From 40.2 s on, every whole frame of camera A had the band's brightness (0.38 of SLOW: 1 ms at gain 248 with the whole frame's window and frame length), so every one was skipped as settling, for the remaining 38 s: no blob, no candidate. The settings writer writes exposure and gain only when they differ from its last write, so a write whose exposure/gain the sensor didn't take is never repeated. Now acam writes them again when 3 frames in a row with unchanged settings fit neither setting's brightness ("# N frames in a row at brightness ...: exposure and gain written again"; counted in the 2 s line). Tested on the sensor with `acam -J 5` (writes FAST's exposure and gain behind the writer's back at 5 s): frame 501 at 0.42, rewritten after 3 frames, from 505 on 1.00 again. Checked against other causes: camera B's brightness stayed at 0.77 through it (not the lighting), and camera A's frames drift 0.37–0.43 over seconds as 1 ms frames at a steady 100 fps do with the lamps' 100 Hz flicker (9.75 ms frames average it out). That write was the only one of 282 band → whole-frame switches in the two evening runs whose landing frame acam misjudged: frame 7688 was in the schedule as a whole frame but was still a band of 90 rows, and 7689, the first whole frame, carries 9754 µs instead of the 996 µs a first whole frame gets. So the write landed a frame late, and its exposure and gain never did. Why (an I2C error would print "settings write" on acam's stderr; the group hold's timing at a frame boundary) is not known. Camera B can't tell whether the ball was still in view: in acquisition it idles without searching.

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

## Start-of-run recalibration (2026-12-16)

The cameras turn between runs (camera B's pitch: -0.19 deg overnight 12-15/16, -1.1 deg on 12-16 evening, when the stored calibration missed by 86 mm), and the galvo's horizontal axis changes its zero and scale. So `follow3d_dual.py` now recalibrates at every start (`--startup recal`, the default; `zero` = the old 3x3 offset zero, `none` / `--no-zero` = as stored):

1. **Galvo warm-up**, none by default since the galvo rewiring of 2026-12-17 afternoon (see "No warm-up after the rewiring" below); before: 20 s, or 10 s when the last start-up scan ended less than 3 min ago (`--recal-warmup-long`, `--recal-warmup-short`, `--recal-rested-s`; `--recal-warmup` forces one; since 2026-12-17, see "Shorter start-up" below): the galvo traces the grid's outline. In the first ~13 s of motion its horizontal mirror wanders by up to +-20 px against the same codes later (campaign grids of 12-15, 12-16, 12-16b, both cameras alike); after the warm-up two passes of the grid agreed within 1.5 px.
2. **Grid**, 7x7 codes at 5 +- 3 V (`--recal-grid`, `--recal-span`), each approached from 0.5 V below and measured from 15 ms after the move (`--recal-settle-ms`; 30 until 2026-12-17), the centre again at the start and the end (drift check, 3 px). For each code fastcam's band is put on the row where acam sees the spot, and each camera's spot frames are taken while the galvo stands still (no frame pairing: fastcam's lines arrive some ms late). acam takes "spot 1" frames as whole frames at 1 ms and gain 1x (`acam -s`, `-i`): at SLOW's 9.75 ms the spot was always "too big" (open point 7). About 4.3 s.
3. **Fit** (`tools/stereo/recal.py`): camera B's pitch and roll (epipolar condition, needs no distance) and the galvo's two offsets and two gains (the beam through the triangulated spot), robustly, every 4th code held out. **Yaw is kept**: it trades almost one-for-one against the galvo's horizontal offset (correlation 0.94-0.97). With a tape measurement, `--wall-mm` (top front edge of the front rail, level, to the wall) sets it.
4. **Accepted** if >= 12 spots fit, epipolar median <= 1 px, held-out codes miss by <= 4 mrad median / 10 max, pitch and roll within 2 deg of the stored ones. Saved to `~/runs/recal_<time>/` (stereo.json, galvo.json, spots.csv, report.txt) and used for the run (`Fusion.set_stereo`). If rejected (or the scan fails), **the tracker stops with an error** (since 2026-12-16 late; before, it fell back to the newest accepted recal of the last 24 h, else `--calib` as stored): start again, or pass `--startup none` to run with `--calib` as stored. A rejected recal's spots.csv and report.txt are still saved.

Offline (`python tools/stereo/recal.py --check`, the 7x7 grid taken from the campaigns' grid runs, scored on their separate hold-out runs): 12-15 2.8-3.0 mm median (stored, fitted to that campaign: 2.6), 12-16 2.0 mm (stored 5.0), 12-16b 3.3 mm (stored 86). Refitting only the offsets left 12-16 at 5.2-5.8 mm: the gains must be refitted. Passes recorded right after switch-on (the warm-up drift) were rejected. Live (12-16, 22:00, no SciPy on the Pi: own Levenberg-Marquardt, same results): 49 codes, 0 dropped, epipolar median 0.56-0.77 px, held out 3.1-3.5 mrad, pitch -1.107/-1.108 deg in two starts; scored on the evening campaign's hold-out run (recorded an hour before) 5.1 mm median, stereo part 0.30 px.

### Shorter start-up (2026-12-17)

`start_dual.sh` to "lead: D ..." took ~41 s (40.9-41.6 s in three starts, 01:41-01:52); now 28 s, and 18 s for a start within 3 min of the last one (a rejected recal, a quick restart). The line `start-up ... s since the program started: ...` gives the phases:

| | before | now | results |
|---|---|---|---|
| ssh, stop leftovers, build, pulse, fastcam up | 5.0-6.9 s | 1.4-1.6 s | - (one shared ssh connection per Pi, both Pis at once; `pulse.sh` leaves a running pulse alone) |
| galvo warm-up | 20 s | 20 s, 10 s within 3 min of the last start-up scan | see below |
| grid scan | 5.1 s | 4.2 s | settle 15 ms instead of 30: same within the noise of two scans in a row (mean 0.24 mrad either way, 7 sessions) |
| fit (`recal.py`) | 7-10 s | 0.7 s | same to 1e-9 (the spots are undistorted once, the beam model is vectorised; `tools/stereo/test_recal.py`) |
| background re-learn | 0.9 s | 0.2 s | same; it runs while the fit computes |
| delay test | 1.7 s | 1.2 s | same (`fit_ramp`: prefix sums instead of a ramp per grid point, same choice on 300 random sets); D 0.87-0.90 ms before and after |

How the warm-up was chosen: paired scans in one session (one program running warm-up, scan and fit several times in a row with acam and fastcam), so that the galvo's run-to-run state changes (below) don't enter. Aim difference between two calibrations = for the same spots, each triangulates with its own stereo and solves DAC codes with its own galvo model; the angle between the two beams (median over the grid). A scan after W s of warm-up against one after 20 s, 1-3 min after the last session: W = 3 s 1.36 mrad, 5 s 0.77 / 0.53, 8 s 0.55, 10 s 0.22; two scans in a row 0.09-0.45. Then 10 s vs 20 s vs 30 s in one session, by the rest before it (time since the last session's scan):

| rest | 10 s vs 20 s | 20 s vs 30 s |
|---|---|---|
| 1 min | 0.60, 0.48, 0.50, 0.54 | 0.18, 1.06, 0.34 |
| 3 min | 0.72, 0.23, 0.22 | 0.38, 0.14 |
| 5 min | **1.93**, 0.29, **3.64** | 0.32, 0.42 |
| 10 min | **1.35** | 9.39 (the "bad state" below ended between 20 and 30 s) |
| 15 min | **1.21** | - |

Within 3 min of the last scan, 10 s gives what 20 s gives (as close as 20 s and 30 s are); after longer rests the 10-20 s stretch still moves the result, so 20 s stays. The rest is the age of `~/.llts_galvo_warm`, touched when a start-up recal's warm-up and scan are done (not the galvo position file: the tracker parks the galvo at its exit, so a run that idled for 10 min would look freshly moved). Live, 02:56-02:57: a start after a rest took 20 s of warm-up and was ready at 28.0 s, a restart 34 s later took 10 s and was ready at 17.7 s; the two aimed 0.30 mrad apart (offsets within 0.001 V). For scale, the old start-up's own results from separate starts differed by 0.5-7.4 mrad (five accepted starts 12-16 23:56 to 12-17 00:44), and over 12 minutes of alternating starts both moved together (horizontal offset 4.250 -> 4.185 V); neighbouring old/new starts differed as much as neighbouring old/old ones. Delay test D: old 0.87, 0.88 ms (and one poor fit, 1.30 ms), new 0.88, 0.88, 0.88, 0.90, 0.88 ms.

A probe from rest (galvo parked ~12 min, then 1 s chunks of the warm-up motion with seven codes measured after each, acam): +-8 px in the first 2 s, then a +-2 px plateau until ~18 s, under 0.5 px after ~30 s against the state after 60 s. Resting at 5/5 V afterwards, the horizontal axis jumped on its own after ~45 s (+27 px at the centre, +5..+15 px at the other codes, growing): the instability below, not the warm-up. Settling: acam spot frames starting 5-10 ms after a move are within 0.08 px (median, p90 0.5) of where the spot ends up.

**acam left running at the end of a run** (fixed): when the tracker stopped while acam was writing to a full stdout pipe (nothing read it any more), acam's SIGTERM only set its stop flag, the write restarted, and `follow3d_dual.py` waited for it forever (seen 2026-12-17, 00:53). It now closes the pipe and kills acam after 3 s.

**The galvo's horizontal axis is not stable.** The two live starts, a minute apart, saw its response at -62.6 and -51.5 px/V (camera B; both cameras alike), the vertical at -67.9 and -67.8. Within one start it held (two passes within 1.5 px). Together with the warm-up wander, the sudden ~16-20 px jumps in campaign grids and the rectangle's jumping corners, this points at DAC channel 1's path (connector, analog stage, the driver's input). The recalibration absorbs whatever state it finds at the start; a change during a run still moves the aim. 2026-12-17: the horizontal axis also takes a "bad" state for minutes at a time: its gain fits at 0.025-0.027 rad/V instead of 0.029-0.034, the response is S-shaped (a ~20 px step between 4 and 5 V on channel 1), held-out codes miss by 4-6.5 mrad and the recal is REJECTED. A shorter warm-up doesn't cause it: in paired sessions the scans after 3-10 s and after 20 s were in it alike; once, after a 10 min rest, it ended between 20 and 30 s of warm-up. 00:52-01:57: 19 of 32 fitted scans (old and new start-up, paired sessions) were in it and 17 of those were rejected; none in the normal state was rejected for its fit (3 more failed the drift check). Starting again usually helps within minutes; the cause is open (DAC channel 1's path, above). All observations, hypotheses and tests: [galvo-horizontal-axis.md](galvo-horizontal-axis.md).

### No warm-up after the rewiring (2026-12-17 afternoon)

The galvo's wander and jumps came from loose wiring shared by both axes ([galvo-horizontal-axis.md](galvo-horizontal-axis.md), "Tests 2026-12-17 afternoon"). After the rewiring, back-to-back 7x7 grid passes from rest (fastrig, both cameras, wall at 0.91 m) were measured against the last three passes:

| rest before | first pass (no warm-up) | after ~8 s | later passes |
|---|---|---|---|
| 2 min | 0.55 / 0.31 px | 0.24 / 0.21 px | within +-0.12 px |
| 11 min | 0.44 / 0.37 px | 0.17 / 0.02 px | within +-0.2 px |

(camera B, u / v; 1 px is about 1.05 mrad). The rest no longer matters, and the first pass is within ~0.6 mrad of a warm galvo. Before, it was +-8 px in the first 2 s, and 10 s vs 20 s of warm-up still differed by 1.2-3.6 mrad after 5-15 min of rest. `--recal-warmup-long` and `--recal-warmup-short` now default to 0 s (were 20 and 10). `--recal-warmup N` still forces a warm-up.

Live, 15:35-15:36, five starts in a row (`start_dual.sh --duration 2`, first after 17 min of rest): all accepted with all 49 codes, held out 2.66-3.02 mrad median, scan repeat drift 0.7-1.7 px (limit 3), D 0.85-0.89 ms. From the command to "lead: D" took 10.4 s for the first start (new ssh connections) and 9.0-9.2 s for the others (program start-up 7.8-7.9 s: recal 5.9, background 0.4-0.6, delay test 1.2). Before: 28 s, or 18 s within 3 min of the last start. Aim difference between the starts: 0.07-0.45 mrad median. One start sat 0.5-0.6 px off on both axes and differs from the others by 0.7-1.2 mrad. Before the rewiring, separate starts differed by 0.5-7.4 mrad.

The scan took 5.3 s here (4.2 s at the usual 2-3 m). Most of it is acam's 6 whole frames per code at 100 fps. Fewer frames per code (`scan_spots(frames=...)`) could save ~2 s, but that is not tested yet.

Open: six starts 20 min earlier (15:12-15:19, the Pis ~15 min after a reboot, same scene) saw camera B's spot at only 20-25 of 49 codes, including the centre ("fastcam 0 frames"). Each start took ~60 s, and every delay test failed. The cause is not known. The sync pulse had just been restarted (see `pulse.sh` below), and the clocks of freshly booted Pis may still be settling.

`pulse.sh` bug (fixed 2026-12-17): the "already running" check added that night called `chip()` before the pwm overlay was loaded. With no pwm chip, `chip()` returned non-zero, and `set -e` ended the script silently. So the first start after every reboot of the Pi 4B stopped with "sync pulse failed". `chip()` now returns 0 when there is no chip.

## Recorded run 2026-12-16 22:15 (60 s, snapshots)

`recordings/track_20261216_221503` (start-up recal REJECTED: the horizontal galvo axis jumped +48 px for ~2 s during the scan, caught by the drift check; the run used the 22:13 recal). 60 s of moving the ball: 12 s in TRACK, 83 tracks (median 94 ms, longest 0.7 s), 114 candidates not confirmed, 60 % of the time in acquisition.

- **Camera A detects the ball** (snapshots: acam's own target on it), but the filter's prediction runs away: two camera B frames 3 ms apart give a speed from pixel noise, camera A's first frame re-places the depth by ~100 mm, and the prediction leaves the ball within ~50 ms; then both cameras' blobs are gated out. Filter tuning (q 1e7-1e10, start uncertainties, measurement noise) changes nothing on replay (17 s in TRACK every time).
- **Camera B is the weak side.** For camera A's used blobs, the ball was in camera B and used 66 %, among camera B's candidates but another blob taken 10 % (the ball ~50 px from the filter's prediction: the depth was off), not among its candidates 14 % (its own tracker on something else, its band elsewhere), no candidate 8 %. Blob pairs both used fit the stereo: 2.1 px off the epipolar line (median, -1.9 px signed: the re-seated camera B), 1.3 mm ray gap.
- **Change (dual_core.Fusion, `assoc_us`):** camera B now follows camera A. Camera A's blob of the object (the one the filter used, else the one at acam's own target) is the reference; camera B's candidates count only on its view ray (gap < 3 mm + 2 mm per ms between the frames, at most 4 ms old). If that blob fails the gate, the filter is re-placed at the A + B point (if within 25 % of its depth; looser let a wrong pairing put the simulation 1.7 m off); none on the ray: camera B's frame counts as a miss. When camera B misses, its band is sent along camera A's view ray around the filter's depth (`line`), not to the filter's projection. Replay: 93 -> 88 tracks, about the same time in TRACK; the band commands can only be judged live.
- Candidates at camera A's left and bottom edges (90 of 164, 12 confirmed) are dark corners / shadows, not outside camera B's view.

## Latency and slow movement, 2026-12-16

The 22:28 run used the accepted 22:28:54 recalibration. The camera lines often arrived in groups. The old loop handled all of A, then all of B, with a single read timestamp for the group. It usually aimed on the first line. Each older B measurement could then replay a whole group of A updates. The median time between logged moves was 17.38 ms despite the 2.5 ms aim period.

- Fuse the frames already waiting in order of mid-exposure, aim once at the end and read the command clock then. There is no wait for a partner frame. Late arrivals across polls still replay the filter history. The filter reuses the measurement covariance from gating and projects single pixels directly.
- Require two consistent B observations before a large stereo correction can replace the track. Relearn motion if the initial depth changes by more than a factor of two. Suppress a command if either camera's last accepted measurement will be over 25 ms old when it takes effect. The cameras can continue tracking through this gap.
- Reduce the jerk noise to `1e9`. Over ten simulation seeds (1–10, 400/300 fps, 22:28 calibration), changing only q from 1e10 to 1e9 reduced the median of the per-run p95 transverse errors from 0.94 to 0.70 mm at slow speed near 580 mm and from 2.25 to 1.82 mm on the original faster path. Individual errors still reached 15.3 and 19.9 mm respectively.
- Blend the calibrated hysteresis correction over 0.2 V of travel on a reversal. An immediate sign change would add 76 mV on the horizontal channel even for a tiny reversal. The 12-14 calibration step tests showed a much smaller band at 0.02 V than at 0.2–0.5 V. The 0.2 V transition is an estimate. The startup fit, voltage limits and jump guard are unchanged.

**Pi 4B timing.** Offline, rows 20,900 through 27,599 (zero based) of the 22:28 log, parsing, batch ordering, fusion and readiness, excluding logs and hardware writes. Mean time per frame in polls ending in TRACK fell from 1.03 to 0.45 ms. Median time for those polls fell from 6.53 to 3.10 ms.

**Recorded moves versus replay.** Each pair below is logged → replay. Reuse the recorded camera searches and poll times, allow 450 µs processing per line plus 3 ms for DAC, mirror and hold. Compare only polls with both a logged move and a replay prediction. Project each aim into acam at its own target time and compare with its local blob interpolated across gaps of at most 6.5 ms. Slow means less than 20 px movement over the surrounding 40 ms. Jitter is the distance of the middle of three slow samples from linear interpolation between its neighbours, with at most 40 ms between samples. DAC replay assumes default limits and guard settings.

| Run | Matched slow samples / triples | Median slow aim difference (px) | Median projected jitter (px) | Median DAC jitter (mV) |
|---|---:|---:|---:|---:|
| 22:28:01 | 516 / 373 | 6.11 → 1.39 | 4.71 → 1.73 | 102 → 25 |
| 22:15:03 | 55 / 20 | 7.46 → 3.18 | 5.41 → 2.33 | 75 → 19 |
| 22:12:10 | 75 / 47 | 6.17 → 1.51 | 5.50 → 2.07 | 104 → 30 |

For 22:28, p95 projected jitter fell from 17.96 to 6.91 px. Median prediction horizon on 1,213 matched polls fell from 26.27 to 13.56 ms. There were 1,278 replay predictions versus 1,588 logged moves. Stale stereo suppresses more commands. Time in TRACK went from 33.3 to 32.9 s. These are conditional estimates. They cannot measure the physical spot, the effect of holding the previous command during gaps, or how the new commands would change camera searches and queue lengths.

To reproduce locally with the copied logs (ignored by Git), use the corresponding recalibration. Both earlier runs used `recal_20261216_221303`.

```sh
d=recordings/dual-20261216
python3 -B tools/track/replay_dual.py "$d/follow3d_dual_20261216_222801" --calib "$d/recal_20261216_222854" --score
python3 -B tools/track/sim_dual.py --calib "$d/recal_20261216_222854" --slow --seed 1
python3 -B tools/track/test_dual.py
```

## Fast throws, 2026-12-16 23:04

The largest delay was in camera A's first detection. In `recordings/track_20261216_230405`, the ball moved from (985, 398) to (361, 598) between 51.769 and 52.019 s. All 29 acquisition frames from sequence 9708 through 9736 reported zero candidates. The first candidate came at 52.059 s near the bounce, B confirmed at 52.103 s and the first move was logged around 52.125 s. Times are relative to the first CSV measurement and use mid-exposure for detections and poll time for the move.

At ~2,600 px/s the ball moves ~25 px in A's 9.75 ms exposure. That spreads the dark centre over more than the ball's diameter. The existing 80% streak pass needed at least 1,200 pixels and 36 px width at A's resolution. Many of the outbound streaks covered just 250–360 pixels and were ~13 px wide. The delay-test fallback of 2.5 ms affects prediction after acquisition. It cannot explain the missing candidates.

- For A's full-height exposures over 5 ms outside spot mode, the same streak pass now also accepts compact, filled streaks 9–22 px wide and 16–60 px long. Keep an existing dark centre for the same object. Check for streaks even when another object has a dark centre. The FAST detector and global brightness thresholds are unchanged.
- During confirmation, follow nearby A observations and predict A's ray at each B exposure. Update B's search band ahead of motion, start A's narrower search early and initialise transverse velocity at the stereo depth. The confirmation deadline stays fixed. A move still requires stereo confirmation, a fresh A depth measurement and the usual readiness checks.

**Snapshot replay.** Five selected outbound segments with clearly visible motion and no original candidate before the bounce. Each row includes every saved A snapshot in the interval. The last column compares the first recovered snapshot with the original CSV candidate time.

| Time (s) | A sequence | Frames with a detection before → after | Earlier first detection |
|---|---|---:|---:|
| 22.191–22.361 | 6082–6099 | 0/5 → 5/5 | 210 ms |
| 44.539–44.709 | 8838–8855 | 0/5 → 5/5 | 190 ms |
| 51.769–52.019 | 9708–9733 | 0/7 → 7/7 | 290 ms |
| 55.077–55.337 | 10104–10130 | 0/7 → 7/7 | 280 ms |
| 57.570–57.780 | 10429–10450 | 0/6 → 6/6 | 240 ms |

Snapshots sample acquisition at about 23 fps out of 100 fps. Background thresholds are rebuilt from periodic snapshots. The detector returned 62 additional candidates across 61 snapshots, none in the first 330 acquisition snapshots. The five segments measure recovery on known misses. Other candidates have no ground-truth labels. On the Pi 4B, mean offline detector time over 1,272 full-window searches went from 2.508 to 2.544 ms.

**Stereo replay.** Keeping the original camera lines, TRACK time rose from 6.0 to 6.8 s. The log had 18 confirmations in 58 attempts and replay had 17 in 41. Median projected difference from A on 469 matched samples fell from 1.77 to 1.58 px. The README's slow-motion figure has only four matched samples here. On the earlier 22:28 run, median slow difference was 1.38 px and projected jitter was 1.76 px (previous replay 1.39 and 1.73 px).

**Limits.** B was idle during the missed passes, so the log cannot measure how soon stereo would lock with the new detector. An offline simulation with A detections available, 19/4 ms initial A/B delays, 8 ms band delay, 4/9% random A/B misses and 30 seeds per speed estimated a median 50 ms from first exposure to a prediction within 10 A pixels at both 5.2 and 6.5 m/s (previously 76 and 77 ms). This needs a live check. The galvo may also reach only part of the image. At an assumed 2.1 m depth, the first two recovered positions on the 51.769 s throw fall outside the configured voltage range and the third falls inside. The limits and calibration are unchanged.

To compare the detectors with identical edge handling, read the first three output columns as sequence, original candidate count and new candidate count. The stereo replay uses the original camera lines separately.

```sh
d=recordings/track_20261216_230405
cc -O3 -Wall -o /tmp/det3_snap tools/track/det3_snap.c -lm
/tmp/det3_snap -s "$d"/*_acam.snap > /tmp/throws.txt
awk '$1 >= 9708 && $1 <= 9733' /tmp/throws.txt
python3 -B tools/track/replay_dual.py "$d"/*.csv --calib "$d/recal_20261216_230439" --score
python3 -B tools/track/test_dual.py
```

## Between-frame prediction and rebounds, 2026-12-16 23:37

In `recordings/track_20261216_233719`, the 2.5 ms limit only allowed an aim after a camera poll. Even moves labelled as coasting waited for a frame. Within each track, the intervals between polls with moves had median 3.29 ms and p95 6.00 ms, including tracking gaps. The CSV records the read time of the poll. It lacks a separate write timestamp.

**Command timing.** `follow3d_dual.AimLoop` now wakes the camera wait at the next command deadline. The same loop handles camera arrivals and timer wakes. Pending frames are fused first. A timeout predicts from the last filter state without advancing the filter or counting a camera miss. The original nominal period was 1,500 µs. See “Adaptive prediction lead” below for the current settings. Busy batches can delay a deadline. Missed ticks are skipped, with no catch-up burst.

The target time includes the estimated solve and write time, the measured mirror delay (0.95 ms here) and half the nominal period by default. The estimate follows actual solve and write durations. Both cameras still need accepted observations within 25 ms of the target time. The voltage limits, deadband, jump guard and startup calibration are unchanged. The normal laser mode is still always on, including when writes stop.

Every tracking write now also goes to `<run>_moves.tsv`. The columns give prediction start, write completion, predicted target time, newest filter time (all monotonic µs), a flag for writes without a new frame, the predicted X/Y/Z in mm and the two commanded voltages. The original CSV stays one row per camera frame. Use the TSV for write counts and intervals.

**Bounces.** Near 21.014 s, B began following the rebound while the filter continued at roughly −8 m/s horizontally. The old track ended after 20 rejected B frames. The revised filter looks for two B detections reversing the incoming motion and checks the new trajectory against A at A's exposure time. It uses the recent stereo depth, estimates the new transverse velocity and restarts the acceleration estimate. In replay it reversed on the 21.021 s B frame. There were nine such corrections. The eight samples labelled slow in the recording's README were close to reversals at 16.94 and 31.24 s. The net displacement over 40 ms was small despite substantial motion.

**False matches.** A person was visible at the right edge in A near 18.47 s. The original log shows four moves on that track and another two around 19.36 s, all at a voltage limit. The snapshots do not establish where the beam landed. Before the first aim of each track, require a plausible ball diameter in both cameras at the corrected depth. Allow 15–75 mm in A for partial and blurred detections and 20–65 mm in B for a nominal 40 mm ball. The check suppressed all six moves in replay. This heuristic cannot identify people or guarantee that a detection is the ball. Keep people out of the beam area.

**What the measurements cover**

- In a Pi 4B test using two stretches of recorded input with real-time scheduling and a simulated DAC, 432 of 982 writes occurred between camera polls. Median spacing was 1.60 ms and p95 was 2.65 ms for intervals under 30 ms. This test excluded live capture, actual I²C writes and full logging.
- On 674 matched polls with nearby A observations, the median difference from A at each prediction's target time fell from 1.06 to 0.94 px and p95 from 42.65 to 4.81 px. This is the original frame-only `--score` comparison with revised fusion. TRACK time grew from 7.0 to 7.1 s, in 20 tracks instead of 22.
- `--timing` isolates the effect of command scheduling with the revised fusion on both sides. It compares the projected point held at each later A detection, only when both schedules supplied a prediction within 10 ms. With 450 µs per frame, 600 µs solve/write time, half-period hold and 0.95 ms mirror delay, the 1,370 matched detections gave median 2.45 → 1.50 px and p95 12.29 → 8.77 px. On the 23:04 run with the 2.5 ms fallback, median was 2.58 → 1.97 px.
- Both comparisons reuse the original searches. Neither measures laser hits. The timing model assumes a step at the midpoint of mirror response and omits voltage clipping. In the original recording 244 of 1,429 commands reached a configured voltage limit.

```sh
d=recordings/track_20261216_233719
python3 -B tools/track/replay_dual.py "$d/follow3d_dual_20261216_233719" --calib "$d/recal_20261216_233752" --score --timing --delay-ms 0.95
python3 -B tools/track/test_dual.py
```

## Fast acquisition and delayed frames, 2026-12-17 00:01

For the throw in `IMG_3041.mov`, A frame 9222 arrived 5.9 ms after stereo confirmation, but its exposure preceded confirmation. The initial filter history discarded that observation. For fast candidates with a close stereo match, the history now starts at the preceding A observation and includes both B hits. A new, independent A measurement can anchor the track at its exposure time if it agrees with the trajectory, stereo depth and innovation checks. The ball-size and freshness requirements still apply.

At the bounce a full-frame A observation arrived about 21 ms late. Keep up to ten B observations so A can corroborate the reversal at the correct time. For a delayed match, require a continuous B path over at least four observations. Use the actual A timestamp for expiry.

The dual launcher now sets 3.1 ms and gain 200 for full-frame search. At 5,100 px/s this reduces motion smear from about 50 to 16 px. A simulated sweep on recorded backgrounds supported the change. Real noise and flicker need checking. FAST and spot settings are unchanged. Explicit acam exposure or gain options retain their prior behaviour. Pass `-- -E 0 -j 64` for the original full-frame settings.

On the original camera lines, the first predicted mirror response moved from 57.2 to 42.9 ms after detection and the response to the rebound came 63.5 ms sooner. On the 23:37 run the median across 14 matched long tracks moved from 55.2 to 43.4 ms. Other recordings showed smaller gains. See `recordings/track_20261217_000103/README.md` and `check_throw.py` in the local recordings for timing assumptions and the coverage comparison.

## Earlier lock in clutter, 2026-12-17 15:49

In `recordings/track_20261217_154902`, five throws started with camera B following the ball and camera A supplying a much nearer object. For example, on A frame 1350 the closest pair of rays gave a depth of 399 mm. B's blob would then be only 8 mm across. Another candidate gave 1,801 mm depth and diameters of about 36 and 38 mm. The old filter committed to the nearer depth, rejected subsequent ball detections and waited for a new acquisition.

At the first depth update, skip candidates that imply a B diameter below 15 mm. The existing size requirement before aiming still uses 20–65 mm in B. If the depth changes by more than a factor of two or the ray gap exceeds 6 mm per metre (6 mm minimum), require another accepted A observation before aiming. The voltage limits, exposure, prediction model and freshness checks are unchanged.

**Offline replay.** Compared with `dual_core.py` at `958479d`, the first modeled mirror responses on throws starting around 6.17, 15.88, 34.66, 50.90 and 57.98 s came 135, 140, 180, 118 and 155 ms earlier. The response at 18.1 s came 7 ms later and the rebound at 34.88 s lost about 30 ms. On 2,131 reachable samples with recent predictions in both runs, median modeled miss barely changed (3.73 to 3.71 mm).

| Recording | Reachable samples | Within 20 mm before | Within 20 mm after |
|---|---:|---:|---:|
| 20261217_154902 | 2,372 | 2,074 (87.4%) | 2,206 (93.0%) |
| 20261217_000103 | 585 | 504 (86.2%) | 500 (85.5%) |
| 20261216_233719 | 1,325 | 1,196 (90.3%) | 1,199 (90.5%) |
| 20261216_230405 | 1,059 | 898 (84.8%) | 918 (86.7%) |

`--coverage` uses the recorded blobs independently of which ones replay accepted. It interpolates B across gaps up to 7.5 ms at A's exposure, checks size and ray agreement, and keeps centres within 0–10 V. Missing predictions and holds older than 10 ms count as misses. Samples are weighted by camera frames, so fast bands count more than slow searches. The model uses each run's calibration with the same 600 µs per frame, 600 µs solve/write and 0.85 ms mirror delay across runs. On the latest run the gain stayed above five percentage points with 350/500 and 900/850 µs frame/write times.

These estimates reuse the original camera searches and assume nominal mirror geometry with voltage clipping. They omit hysteresis, jump limiting, the deadband and physical spot measurements. In the actual 15:49 run 1,243 of 4,821 writes reached a voltage limit.

```sh
d=recordings/track_20261217_154902
python3 -B tools/track/replay_dual.py "$d"/*.csv --calib "$d"/recal* --coverage --frame-us 600 --delay-ms 0.85
python3 -B tools/track/test_dual.py
```

## Experimental fast aim, 2026-12-17

Run `tools/track/start_dual.sh --fast-aim` to try it for one session. Omit the flag for ordinary tracking. The option also works with `sim_dual.py` and `replay_dual.py`.

Camera B can start a track on the first detection along camera A's predicted ray. The pair must pass the existing depth, freshness and ball-size checks. The rays must pass within 6 mm up to 1 m, scaled by distance beyond that. A weaker match still goes through ordinary confirmation. Fast aim skips the wait for the filter's position uncertainty to settle.

1. On the first close match, aim at the current filtered 3D position, even if camera A already estimated velocity. Issue the request immediately, including partway through a batch.
2. On the next accepted exposure from either camera, add velocity times the lead time.
3. From the third distinct exposure onward, include acceleration using the existing filter. Later observations refine all three estimates.

Misses, rejected blobs, duplicate timestamps and timer ticks do not advance the prediction. Losing the track resets it. The deadline, voltage limits, jump guard and laser switching rules still apply. A false match can now move the galvo on a single pair.

**Offline comparison.** Across the four recordings in the preceding section, 37 fast starts had an aim in both modes for the same acquisition candidate. The median first modeled mirror response came 8.7 ms earlier. Six more fast starts had no corresponding normal-mode aim. The recordings cannot establish whether those extra starts were correct. With 600 µs per frame, 600 µs for solve and write, and 0.85 ms mirror delay, modeled coverage within 20 mm changed as follows.

| Recording | Normal | Fast aim |
|---|---:|---:|
| 20261216_230405 | 996/1,144 | 1,004/1,144 |
| 20261216_233719 | 1,252/1,383 | 1,249/1,383 |
| 20261217_000103 | 506/601 | 511/601 |
| 20261217_154902 | 2,508/2,727 | 2,514/2,727 |

These figures use the current replay code in both modes and the original camera searches. They do not measure the physical spot.

## Adaptive prediction lead, 2026-12-17

The dual tracker now estimates how long each command will remain in effect. It predicts through the solve and DAC write, the measured mirror delay, and half the estimated interval until the next write. The last term uses `--hold` (default 0.5). The minimum interval between attempts is now 1,000 µs. The estimate only affects prediction, so a busy poll cannot slow down the scheduler. Fast aim remains optional and still suppresses motion lead on the first stereo fix.

Each completed write contributes 25% to a moving average of write intervals. At default settings, samples are limited to 1–3.5 ms and pauses over 6 ms reset the estimate. Losing readiness or staying inside the DAC deadband also resets it. The end-of-run summary reports the mean rate, median gap and 95th percentile gap for consecutive writes. For a comparison with the previous schedule and hold, use `--aim-us 1500 --fixed-hold`.

For a centred input beam the tracker solves both mirror angles directly in the rolled head coordinate system. Shifted and tilted beams retain the iterative solver. The regression tests compare both solutions across 315 points. The voltage limits, jump guard, freshness checks and camera settings are unchanged.

**Pi 4B test with simulated DAC.** Replaying a 280 ms section of the last throw in `track_20261217_172218` with 350 µs simulated DAC time and 430 µs per frame for I/O and logging gave these medians over repeated trials. The Pi ran the real fusion and angle calculations. The timing model reused recorded poll times and simulated the other costs.

| Configuration | Writes in 280 ms | Median gap | 95th percentile gap |
|---|---:|---:|---:|
| Previous, 1,500 µs | 112 | 2.62 ms | 3.87 ms |
| Adaptive, 1,000 µs | 155.5 | 1.61 ms | 3.09 ms |
| Adaptive with fast aim, 1,000 µs | 156 | 1.63 ms | 3.06 ms |

In a separate offline coverage replay of that entire run, the modeled beam passed within 20 mm at 1,148 of 1,232 reachable samples with the old settings and 1,158 with the new settings. This uses 800 µs per frame and a step at the mirror midpoint. Physical spot accuracy and sustained write rate still need a live run.

```sh
d=recordings/track_20261217_172218
python3 -B tools/track/replay_dual.py "$d"/*.csv --calib "$d"/recal* --coverage --frame-us 800 --delay-ms 0.88 --aim-us 1500 --fixed-hold --work-us 630
python3 -B tools/track/replay_dual.py "$d"/*.csv --calib "$d"/recal* --coverage --frame-us 800 --delay-ms 0.88
```

## Open points, to check on the hardware
1. **Pi 4B CPU:** before the 22:28 replay changes, with camera A capped at 400 fps the fusion took ~72 % of a core (acam 25 %). Measure the new loop live, including galvo moves, and watch the lines' `lag_us` in the CSV. Raising `--a-max-fps` needs a faster fusion.
2. **Band writes in the 1280×800 mode** (Deployment, step 3).
3. **The switch:** done 2026-12-15 for the exposure: an increase lands one frame late, a decrease at once (Checks and fixes, 2026-12-15). Still open: the brightness check flags most FAST frames as settling under the evening lights (same section); watch `settling` in the 2 s line on the next tracking run.
4. **The exposure-time model** (Time, above): done 2026-12-15, holds within ~15 µs.
5. **Brightness:** the "too dark" share under the real lights, and how often FAST misses on the dim wall (switches to SLOW per 2 s).
6. **UART:** fastcam's 300 lines a second (~60 kB/s of 300 kB/s at 3 Mbaud). Gaps in camera B's `seq` show dropped lines; UDP is the backup.
7. **The galvo zero:** done 2026-12-16, replaced by the start-of-run recalibration (above). Both suspicions held: acam's spot at 9.75 ms was always "too big", and fastcam's sweeping band rarely covered it. `--startup zero` still has both problems.
11. **The galvo's horizontal axis** (DAC channel 1) changes zero and scale between runs (start-of-run recalibration, above).
8. **Band policy** (camera B): compare the default with `-A`.
9. **A moving ball** — measure the physical spot and command intervals after the replay changes.
10. **Pi 3B power** (undervoltage, above).
