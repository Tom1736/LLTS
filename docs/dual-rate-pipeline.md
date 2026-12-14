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
| Exposure | 1 ms (`-e`) | 9.75 ms: the most 100 fps allows (`-E`) |
| Frame rate | the most 1 ms allows: VTS = max(exposure + 30, rows + 56) lines, so **~805 fps** for bands up to 99 rows, slower for taller bands (`-M` caps it) | 100 fps (`-f`) |
| Gain | 248 (`-g`, 15.5×) | 64 (`-j`, 4×): 2.5× FAST's brightness |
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
Everything is on the Pi 4B's clock, in the convention of a 1 ms exposure's timestamp: a frame of exposure e counts at timestamp − (e − 1 ms) / 2, so frames of any exposure compare by their middle of exposure. This assumes the global-shutter exposure ends at a fixed point before the timestamp; **it needs an optical check** (`sync_check.py` with different exposures).

The Pi 3B's frames (fastcam) come onto this clock through the shared 10 Hz pulse. Both cameras print `since_us` (frame timestamp minus a reference edge) and that edge's realtime; acam's frames give each edge's time on the Pi 4B:

    t_fastcam = edge_on_Pi4B + since_fastcam + remote_offset_us

`remote_offset_us` is −100 µs (`--remote-offset-us`), measured optically with `timing_check.py` on 2026-12-14 (before: −160 from `sync_check.py`). Camera A's SLOW frames get 1.9 ms added to the model below (measured the same night; see "Checks and fixes, 2026-12-14").

## Filter
- **State:** position, speed and acceleration in 3D (the calibration's camera A frame), white-jerk noise q = 1e10 mm²/s⁵.
- **Measurements:** each blob is its own measurement: a view ray in normalised undistorted coordinates, at that frame's own time. Camera A every ~1.25 ms in FAST (10 ms in SLOW); camera B every 2.5 ms, its lines ~2 ms late over the UART. A late measurement makes the filter go back to its saved state before it and apply the later ones again.
- **Why the miss is small:** the cameras sit 165 mm apart, so one camera's horizontal measurement mixes sideways position and depth. A depth error of d turns into about d × 165 / distance of sideways miss (~1/11 at 1.9 m). Vertical needs no depth. With both cameras fast, the depth is pinned well.
- **Depth anchor:** the first camera A blob after a start triangulates with camera B's ray at that same moment.
- **Camera A steering:** camera A finds its own way in FAST. It gets a `pred` (the filter projected into camera A at its next frame, with a 3σ window) when it missed, when it is in SLOW, or when it follows something other than the blob the filter took; at most one per 4 ms.
- **When it aims:** every `--aim-us` (2.5 ms) on whatever frame comes, only while camera A has agreed within the last 25 ms and the position σ is small.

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
- `--no-aim`, `--calib`, `--laser-gpio` (26; −1 = don't switch), `--laser-always-on`, `--aim-us` (2500), `--lost-runs` (5 camera B frames), `--a-lost-ms` (60), `--remote-offset-us` (−100, measured 2026-12-14), `--confirm-ms`, `--q`, `--a-px`, `--b-px`, `--no-jump-guard` / `--jump-guard` (the galvo flip-flop guard, below).
- acam options after `--`: `-W` misses to SLOW (2), `-x` SLOW misses to drop (5), `-g` / `-j` gains (248 / 64), `-M` FAST frame-rate cap, `-Y` tallest band (240).
- fastcam options: append to `fastcam.sh`'s command line on the Pi 3B (`-A`: rewrite the band every frame).

**Logs:** `~/runs/follow3d_dual_*.csv` (one row per frame of either camera), `*_lines.txt` (both cameras' raw lines), `/tmp/fastcam.log` on the Pi 3B ("#" lines only).

**Offline:**
```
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
1. **Pi 4B CPU:** with camera A capped at 400 fps the fusion takes ~72 % of a core (acam 25 %). Moving objects (more replays, galvo moves) not measured yet; watch the lines' `lag_us` in the CSV. Raising `--a-max-fps` needs a faster fusion.
2. **Band writes in the 1280×800 mode** (Deployment, step 3).
3. **The switch:** whether the first frame after a switch gets the old or the new exposure (settling frames in the 2 s line), and that exposure and gain (0x3500–0x3502, lines × 16; 0x3509) take effect under the group hold.
4. **The exposure-time model** (Time, above): 9.75 ms against 1 ms, optically.
5. **Brightness:** the "too dark" share under the real lights, and how often FAST misses on the dim wall (switches to SLOW per 2 s).
6. **UART:** fastcam's 300 lines a second (~60 kB/s of 300 kB/s at 3 Mbaud). Gaps in camera B's `seq` show dropped lines; UDP is the backup.
7. **The galvo zero** with acam's spot at 9.75 ms and gain 64 (the spot may be large or saturated) and fastcam's sweeping band.
8. **Band policy** (camera B): compare the default with `-A`.
9. **A moving ball:** everything above was measured on a still one.
10. **Pi 3B power** (undervoltage, above).
