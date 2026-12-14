# IMX219 (colour, rolling shutter) instead of one OV9281: evaluation

2026-12-08. Question: how much does the global shutter do for this project, and what would it mean to replace one of the two OV9281 cameras with an IMX219 colour sensor?

## Short answer

- **The shutter barely matters for how the ball looks.** Rolling-shutter skew across a ball a few rows tall is a fraction of a pixel, far below the 1 ms motion blur.
- **It matters for timing.** Every part of the tracker assumes that each pixel of frame *n* on both cameras shows the same instant: stereo pairing, band switching, the flicker correction, `sync_check.py`. A rolling-shutter camera breaks that assumption row by row. A pair with one global-shutter and one rolling-shutter camera is the worst case for stereo, because the error doesn't cancel the way it does between two identical rolling-shutter cameras.
- **Everything in it can be fixed in software,** but the fixes reach into the core (triangulation, band schedule, flicker). Two hardware questions also have to be measured first: whether the IMX219 moves its window cleanly while streaming, and whether it locks to the sync pulse.
- **The bigger practical cost is light and field of view, not the shutter.** In the Pi's 640×480 mode, each output pixel gets about 4–5× less signal than now. Keeping today's 66° view in that mode needs a ~1.1 mm, near-fisheye lens. The full-sensor mode keeps the light but reads ~3× slower per degree of view, which breaks the 400 fps band mode.
- **Recommendation:** don't swap a tracking camera for an IMX219. If colour is the goal, look at the OV9782, the colour, global-shutter version of the OV9281. If a colour picture is wanted for people or recordings, add a third camera instead of replacing one.

## The two sensors

| | OV9281 (now) | IMX219 |
|---|---|---|
| Shutter | global: all rows expose at once | rolling: each row starts one row time after the previous one |
| Pixels | 1280×800 mono, 3 µm | 3280×2464 Bayer colour, 1.12 µm |
| Sensor size | 3.84 × 2.40 mm | 3.67 × 2.76 mm |
| Mode used / candidate | 640×400 **skipping** (one 3 µm pixel per output pixel, 9 µm²) | 640×480 (2×2 analogue binning of a centre 1280×960 crop) or 1640×1232 (2×2 binning, full sensor); 5 µm² per output pixel |
| Row time | 7.97 µs (HTS 1530 at 192 MHz) | 9.45 µs binned, 18.9 µs unbinned (line length 3448 at 182.4 MHz on 2 lanes, doubled rate in the binned modes) |
| Minimum vertical blanking | (VTS ≥ exposure + 30) | 32 rows = 0.30 ms |
| Frame-synchronous register writes | group hold 0x3208, measured pixel-exact on both Pis | the Pi driver uses none; whether 0x0104 (grouped parameter hold) works is untested |
| IR | sees 850 nm | standard modules have an IR-cut filter |

IMX219 numbers are from the Raspberry Pi kernel driver (`drivers/media/i2c/imx219.c`, rpi-6.12.y): `IMX219_PIXEL_RATE 182400000`, `IMX219_PPL_DEFAULT 3448`, a rate factor of 2 for `IMX219_BINNING_X2_ANALOG`, `IMX219_VBLANK_MIN 32`. That matches the driver calling the 640×480 and 1640×1232 modes "60 fps" at a frame length of 1763 rows: 1763 × 9.45 µs = 16.7 ms. They have not been measured on our Pis.

## Field of view, resolution and light

Keeping today's view (66.7° × 44.8°) leaves two choices on the IMX219.

| | OV9281 640×400 (now) | IMX219 640×480 + ~1.1 mm lens | IMX219 1640×1232 + ~2.8 mm lens |
|---|---|---|---|
| Lens for ~66° horizontal | 2.85 mm (fitted) | **~1.09 mm**: near-fisheye, heavy distortion | ~2.8 mm, like today |
| Vertical view | 44.8° | ~52° | ~52° |
| Pixels per degree | 9.6 | ~9.6 | ~24.6 |
| 40 mm ball at 2.5 m | ~8 px across | ~8 px | ~20 px |
| Readout time per degree of view (vertical) | **71 µs** | 86 µs | **222 µs** |
| Signal per output pixel at equal exposure | 1 | **~0.2–0.28** (5/9 of the area × colour filter ~0.35–0.5) | ~0.2–0.28 |
| Total light on the ball image | 1 (skipping wastes ¾ of it) | ~0.2–0.28 | ~1.3–1.5, spread over ~6.5× more pixels |
| Pixels per row to process | 640 | 640 | 1640 (2.6×) |

QE differences are not included: I don't have numbers for either sensor at our lamp's spectrum.

- **640×480 mode:** the readout speed is close to today's, so the band mode survives. But the camera gets 4–5× less light per pixel in a scene that is already short of light (1 ms at gain 154; dim wall is the second most common cause of misses, see [detection-data-2026-12-02](test-reports/detection-data-2026-12-02.md)), and it needs a very short lens. Distortion that strong makes calibration and the epipolar gate harder.
- **1640×1232 mode:** about as much total light on the ball, and finer resolution. But reading the same angle takes ~3× longer, and each row has 2.6× more pixels. It is too slow for the Pi 3B (already 2.13 of 2.5 ms per search frame) and doesn't fit the 400 fps band mode (below).
- The camera's own Pi mode at 640×480 with the stock lens (62° on the full sensor) would see only ~26° horizontally. That rules it out without a lens change.

## What the rolling shutter changes

### 1. Shape and blur: no effect worth counting

With the ball at 2.5 m and 3 m/s sideways:

- 640×480 mode: the ball spans ~8 rows = 76 µs; it moves ~0.04 px in that time.
- 1640×1232 mode: ~20 rows = 190 µs; ~0.3 px.
- The 1 ms exposure blurs it by ~0.6–1.5 px either way.

The global shutter buys nothing here.

### 2. Stereo timing: the main problem

In a rolling-shutter frame, row *r* of the band is exposed at `t_frame + r × 9.45 µs`. The band is always read from the frame start, wherever it sits (`y0` picks the rows, not the time). Camera A (global shutter) exposes all rows at once. So the time between A's view and B's view of the ball depends on where the ball sits in B's band.

| Readout span (640×480 mode) | Rows | Time spread |
|---|---|---|
| Tracking band (48-row equivalent, 5.4°) | ~49 | 0.46 ms |
| Search band (160-row equivalent, 18°) | ~164 | 1.55 ms |
| Full frame | 480 | 4.5 ms |

In the 1640×1232 mode, each of these is ~2.6× longer.

With the cameras side by side (165 mm baseline), a time mismatch Δt during sideways motion becomes a disparity error. Depth error ≈ (Z/b) × v × Δt, and Z/b ≈ 15 at 2.5 m:

| Sideways speed | Δt 0.25 ms | Δt 0.8 ms | Δt 1.55 ms |
|---|---|---|---|
| 1 m/s | 4 mm | 12 mm | 24 mm |
| 3 m/s | 11 mm | 36 mm | 70 mm |

For comparison, the open timing question in [crop-tracking-2026-12-02](test-reports/crop-tracking-2026-12-02.md) is about 0.1–0.27 ms. Vertical motion turns the mismatch into ray gap instead (3 m/s × 1.55 ms ≈ 5 mm), which still passes the 10 mm gate.

Two identical rolling-shutter cameras, synchronised and with level rows, would see the ball on almost the same row at almost the same time, so this would mostly cancel. One global-shutter and one rolling-shutter camera can't cancel it.

**Fix:**
1. Give each detection its own exposure time: `t_frame + (row − y0) × row_time` (+ half the exposure, the same on both cameras).
2. Shift camera A's measurement to B's time with A's filter velocity before triangulating, or feed each camera's 2D measurement into the 3D filter at its own time.
3. Pick the sync offset so that A's exposure meets the middle of B's tracking band. Then the remaining shift is small, and an error in the velocity costs little.

Today `follow3d_crop.py` pairs by frame sequence and assumes one instant, so this is a change to the core of the tracker.

### 3. Band mode at 400 fps

A 2.5 ms frame minus 0.30 ms of blanking leaves ~232 rows.

- **640×480 mode:** 232 rows ≈ 25°. The tracking band and the 160-row-equivalent search band both fit.
- **1640×1232 mode:** 232 rows ≈ 10°. The tracking band fits (5.4° ≈ 127 rows). The search band does not: the search would need about twice as many positions, or a lower frame rate, and takes longer to find the ball.
- The search sweeps both cameras over the same rows in the same frame. A slower camera sets the pace for both.

### 4. Moving the window and locking the frame

`aimcam_crop.c` writes the band's window, output size and VTS in one burst under the OV9281's group hold, and it knows exactly which frame each write lands in. That was measured (`tools/crop/band_test.c`). For the IMX219:

- The window registers (y start/end 0x0168/0x016A, output size 0x016E) and the frame length (0x0160) can be written while streaming. The Pi driver writes VTS and exposure straight away, without any hold.
- The register map is SMIA-style, which normally includes 0x0104 (grouped parameter hold). Whether it applies window changes cleanly at a frame boundary is **unknown**. If it doesn't, the band schedule doesn't know which frame got which band.
- Analogue binning and the Bayer pattern probably restrict the window start to a multiple of 2 or 4 rows. That needs checking.
- `framesync.h` locks the frame to the 10 Hz pulse by changing VTS every frame. In principle that ports, but the phase error and the "within one row" result have to be measured again.

### 5. Flicker

The lamp flickers at 100 Hz, ±12 % at 1 ms exposure. With a rolling shutter, rows of one frame see different lamp phases. The steepest slope is ~7.5 % per ms, so a search band (1.55 ms) can carry a brightness ramp of up to ~12 % from top to bottom. The lamp phase now depends on `row − y0`, not only on the frame's place in the 4-frame cycle.

- Today's correction (one gain per frame, background learned per flicker phase) isn't enough.
- **Fix:** a gain per row, from the median of each band row against the background. That is cheap, but it is new code.

### 6. Laser spot, galvo zero, sync check

- The galvo zero and the calibration campaign use the spot at rest, so the shutter doesn't affect them.
- `sync_check.py` measures with a moving spot. For a rolling-shutter camera, its row term becomes correct for that camera. (For the OV9281 it is wrong, see the side finding below.)

## What colour would give

- **Laser glare.** Glare is the most common cause of camera A's misses (60 %). The laser lights mostly one colour channel, so the halo around the spot could be told apart from the dark ball. The saturated core is white in all channels and carries no colour. The laser's wavelength isn't in the repo yet.
- **A coloured ball.** An orange ball found by hue instead of darkness would make the tracker independent of the wall's brightness. But colour noise is high in dim light, and today's target is dark.
- **Only on one camera.** Stereo needs a detection in both images. Colour helps only the misses of the camera that has it.
- **Mono detection on the raw Bayer image still works.** The detector compares each pixel with its own learned background, which already absorbs the differences between colour channels. A dark ball is dark in every channel.
- **Lost option:** the IR-cut filter rules out the 850 nm floodlight in [detection-plan.md](detection-plan.md). A NoIR IMX219 would keep it, but then the colours are off.

## What the swap would take

Hardware:
- A new pocket in the head for the IMX219 module and its lens (`cad/head-mount`). The baseline (`cam_spacing` 165 mm) may change.
- A lens choice (1.1 mm for 640×480, or ~2.8 mm for 1640×1232).
- Put it on the **Pi 4B**. The Pi 3B has no CPU left, and the 1640-wide mode is out of the question there.

Software:
- `aimcam_crop.c`: the IMX219's register map and modes (it uses `MEDIA_BUS_FMT_Y8_1X8` / `V4L2_PIX_FMT_GREY` now, Bayer `SRGGB8`/`SBGGR8` instead), the band burst, the row time, the per-row flicker gain, and a timestamp per detection.
- `framesync.h`: row time and VTS register.
- `follow3d_crop.py`: per-camera image geometry (13 lines assume 640×400 or 1280×800; the `hint`/`line` commands send coordinates in the other camera's pixels), and time-aligned triangulation.
- `sync_check.py`: row term for the rolling-shutter camera only.

Calibration:
- Intrinsics of the new camera (checkerboard), then stereo and galvo calibration again.

Tests:
- Window switching (as in `band_test.c`), frame sync lock, and the light comparison (below) before any of the above.

## Alternatives

- **OV9782:** the colour version of the OV9281 (1280×800, 3 µm, global shutter, same OmniVision family). It should keep the timing model, the band mode and most of the register code. It still loses light to the colour filter (~2–3×). Check the register differences, the module size and the lens before buying.
- **Raspberry Pi Global Shutter Camera (IMX296):** global shutter, colour or mono, 3.45 µm pixels. It is bigger (C/CS mount). Its row time and window switching are untested here.
- **Glare without colour:** gate the laser with a GPIO, already in the detection plan. A filter that blocks the laser's wavelength would also stop the cameras from seeing the spot, which the galvo zero and the calibration need.
- **Colour for people or recordings:** a third camera, not part of the tracking loop.

## If you try the IMX219 anyway

Cheap tests first, in this order, on the Pi 4B:

1. **Row time and mode:** stream 640×480 binned 8-bit and check the row time with a flashing LED: the row where the flash starts moves by one row every 9.45 µs.
2. **Window switching:** port `band_test.c`. Move the y window while streaming, with and without 0x0104, and check which frame each write lands in and whether any frame comes out half and half.
3. **Frame sync:** lock to the 10 Hz pulse through VTS and log the phase error.
4. **Light:** same scene, 1 ms exposure, compare mean grey, noise and the ball's contrast at 2.5 m with the OV9281 at gain 154.

Only if all four pass is the software work worth starting.

## Side finding: the −160 µs sync offset is probably an artefact

`tools/track/sync_check.py` computes `dt_frame = dt_spot − (row_B − row_A) × LINE_US`, as if the OV9281 had a rolling shutter. It doesn't, so that term shouldn't be there.

- On 2026-12-01, camera B was pitched −2.29° relative to A: about 19.5 rows at 640×400. 19.5 × 7.97 µs ≈ 155 µs. The measurement gave +159 / +166 µs (horizontal sweeps), and that became `SYNC_OFFSET_US = −160` in `follow3d.py`, `follow3d_crop.py` and `aimcam -O`.
- The 2026-12-02 report then found the stereo error growing with vertical speed "as if the cameras were ~0.1–0.27 ms apart after the −160 µs correction". That fits an offset the correction itself put in.
- The 12-01 CSV (it has the uncorrected `dt_spot_us` column) was in the Pi 4B's `~/runs` and is gone since the reflash. The vertical sweep (+96 µs) doesn't fit as neatly, and the sign of the row difference isn't recorded anywhere I found. So this is likely, not proven.
- **Check:** run `sync_check.py` again without the row term, or with `--sync-offset-us 0`, and compare the stereo error against vertical speed. Since 2026-12-07, B's relative pitch is ~0°, so the row term would be small in a new run anyway.
