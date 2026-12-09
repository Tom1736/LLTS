# Replacing the fried OV9281: another OV9281 or an IMX219? Panel result

2026-12-09. One OV9281 is dead; the other keeps working. Buy the same camera again (DFRobot SEN0634, CHF 28.90) or the Waveshare 26184 IMX219 colour camera (CHF 26.90)?

Ground rules: software effort doesn't count. Assume the finished software for either option exists and works well (per-row timestamps, time-aligned stereo, per-row flicker gain, colour detector). Judge only how the finished system would perform. Five agents worked independently from the same brief. Each checked [imx219-evaluation.md](imx219-evaluation.md) and the IMX219 proposal (author unknown) against driver source, datasheets and the repo.

## Verdict: buy the OV9281 again

| Panelist | Vote | Confidence | Main reason |
|---|---|---|---|
| Sensor physicist | OV9281 | 80 % | Light: ~1/7 the electrons per pixel, ~0.55× the SNR over the whole ball |
| Stereo tracking engineer | OV9281 | 75 % | Reads 3.2× slower per degree of view: search and coasting bands at 160–230 fps instead of 400+ |
| Detection engineer | OV9281 | 75 % | Stereo needs both cameras; the coloured ball that colour needs weakens the mono camera |
| Fact-checker | OV9281 | 75 % | The proposal's main advantages are wrong, unverified, or available to a mono camera too |
| Systems / risk | OV9281 | 80 % | Matched pair, one spare for both Pis, bounded worst case |

All five votes agree, but none is above 80 %. What's left is uncertainty about measured numbers, not a split in opinion: nobody has measured the IMX219 on our Pis.

A caveat on objectivity: all five worked from one brief, so a framing error in it would be shared. The decisive points don't depend on it. They follow from driver constants, sensor geometry and the 2026-12-02 data.

## Why

**1. Light.** The IMX219 needs its full sensor for the full view: with the stock 2.85 mm lens, the 640×480 mode is a 28° × 21° crop. In the full-view mode (1640×1232, 2×2 binned) each output pixel is 5 µm² behind a colour filter.

| Wall at 25 grey levels, 1 ms | Electrons per pixel | Ball pixels at 2.5 m | Whole-ball SNR |
|---|---|---|---|
| OV9281 640×400 (today) | ~170 | ~45 | ~80 |
| IMX219 1640×1232 binned | G ~23, R ~20, B ~7 | ~325 | ~38–52 |
| IMX219 3280×2464 | G ~6, R ~5, B ~2 | ~1300 | ~44 |

These are estimates. The OV9281 rows come from the noise model measured on 12-02; there are no published QE or read-noise figures for the IMX219. If the OV9281's 640×400 mode skips pixels instead of binning them (see corrections below), the IMX219's per-pixel figures double. Even then it only ties on whole-ball SNR. The scene has since got darker (mean grey ~18).

**2. Readout per degree of view.** OV9281: 71 µs per degree. IMX219 full view: ~225–232 µs per degree (9.76 µs per binned row on kernel 6.18, 24.6 rows per degree).

| Band, 1 ms exposure | OV9281 | IMX219 full view |
|---|---|---|
| Tracking band (5.4°) | 805 fps | ~636 fps |
| Search band (18°) | 578 fps | ~222 fps |
| Coasting band (26°) | 428 fps | ~161 fps |
| Most rows at 400 fps | ~300 rows ≈ 31° | ~224 rows ≈ 9° |

**3. Stereo needs both cameras.** A 3D point needs a detection in both images, so the pair is capped by its weaker camera. The IMX219 has to go on the Pi 4B, so the Pi 3B keeps a mono OV9281 either way. Estimated recall of the finished systems:
- Two OV9281s, black ball, laser gated: **~98–99 %** for the pair.
- IMX219 plus OV9281 with a fluorescent ball: **~91–96.5 %**. A fluorescent ball is only ~0.55–0.8 of the wall's brightness in mono, lighter than the ball's own shadows.
- With a dark, saturated ball instead: about equal to two OV9281s.

**4. Laser gating doesn't suit a rolling shutter.** Gating the laser off during the exposure removes glare, the biggest cause of misses, in both options. With the OV9281 the laser can still be on ~60 % of the time. With the IMX219's band, exposure plus readout cover ~2.2 of every 2.5 ms, which leaves ≤ ~11 %. Without gating, colour shrinks the glare halo only 2–3×, about what 10× less gain does for a mono camera. The spot's saturated core is white in every channel.

**5. What colour really buys here.**
- **Real gain:** it can reject real 3D look-alikes that stereo checks pass, such as a hand at the ball's depth or the ball's own shadow. This only works with a coloured ball, and only in one camera.
- **Small gains:**
  - finer resolution: depth noise 18.8 → 14–16 mm, but the laser miss of ~20 mm is set by the ball's radius;
  - 8 MP stills for calibration and recordings.
- **Not real:**
  - "the dim wall stops mattering": the ball is lit by the same lamp;
  - "blurred streaks keep their colour": blur mixes colour exactly like brightness;
  - "colour ignores flicker": the noise still swings ±12 %.
- **Colour noise:** in the darkest patch (OV9281 grey ~12), colour SNR is ~1–1.6 per Bayer quad and ~10–14 over the whole ball. Good enough to confirm a candidate blob, not to classify single pixels.

**6. What residual timing error is left is negligible.** With ideal per-row time alignment, the mixed pair leaves ~2–7 mm of depth error. Only ~3 % of that reaches the laser, because the galvo sits between the cameras and a depth error lies almost along the beam. Not a reason either way.

## Corrections to the two input documents

Proposal (IMX219.md):
- **"~805 fps" for the OV9281:** the computed ceiling at 1 ms exposure, never measured. The band tracker runs at 400 fps.
- **"1007 fps at 75 rows":**
  - from a reader's comment under the Hackaday article (raspiraw);
  - a 640-wide centre crop, ~28° × 3.4° with this lens;
  - not the full view.
- **The "640×80 1000 FPS" mode and the "two register banks":** both exist only in a 2021 patch that was never merged. The 1000 fps figure is for 4 CSI lanes.
- **"Our EKF already fuses each measurement at its own time":** false. `follow3d_crop.py` pairs frames by sync label (this only affects effort).
- **"Identical cameras go blind together":** false. A's misses are mostly glare, B's mostly the dim wall. With stereo, different failure modes add up, they don't cover for each other.
- **"77 % too dark":** the repo says 58 % (12-02).
- **"~4 extra blobs per frame":** v3. detect2 gives 0.055 per frame and none in 11,214 empty frames.
- **"79.3°" for both:**
  - the OV9281 measures 75.6° diagonal;
  - the IMX219 at 2.85 mm gives 65.6° × 51.7° (77.8° diagonal).

Evaluation ([imx219-evaluation.md](imx219-evaluation.md)):
- **The OV9281's 640×400 mode is probably H-binned and V-skipped, not plain skipping.**
  - The driver writes 0x3821 = 0x01; datasheet bit 0 is horizontal binning. That makes ~18 µm² per output pixel, not 9.
  - The IMX219's light ratios then halve: ~0.10–0.14 per pixel, ~0.7–1.0 in total on the ball.
  - Check: at the same brightness, the noise should be ~1/√2 lower in 640×400 than in 1280×800.
- **The Pis run kernel 6.18:**
  - binned IMX219 modes use analogue binning at both 8 and 10 bit;
  - 9.76 µs per row, not 9.45 µs;
  - 224 band rows at 400 fps, not 232.
- **Total light on the ball** was 1.4–2.0×, not 1.3–1.5×, even under its own skipping assumption.
- **"The OV9281 sees 850 nm":** the module has an IR-cut filter, so does the IMX219. The 850 nm floodlight needs a lens without the filter, which is possible only on the OV9281 side if colour is to be kept.
- **Set aside under the ground rules:** the effort arguments ("reaches into the core", the work list, the test order), and the uncorrected depth-error table.

## What would change the verdict

These are hardware measurements, not software work:
- **Light (physicist):** the IMX219's binned green pixel collects ≥ 0.4× the OV9281's electrons (estimate: ~0.14×), with ≤ 3 e⁻ read noise.
- **Band test (tracking engineer):** an 8-bit binned 1640 band on the Pi 4B shows ~9.8 µs rows, clean window jumps every frame, and ≥ 98 % ball detection at 1 ms in today's light.
- **Target (detection engineer):** a coloured ball that stays ≤ 0.35 of the wall in mono, with ≥ 5σ colour difference per Bayer quad on the darkest patch.
- **Scene (physicist):** the wall gets ≥ 4× more steady light, and confirming candidates, not finding them, becomes the bottleneck.

Without these, the IMX219 is a bet on numbers nobody has measured. The OV9281 puts the rig back where it was measured (~20 mm miss up to 2.5 m/s).

## Practical notes
- **Before fitting the new camera, find out why the old one died** (ribbon, short, inserted live).
- **On arrival, check the new OV9281's focus:** the lens is fixed and units differ (camera B's blur on 12-07).
- **Cables:**
  - SEN0634: 15→15 and 15→22 cables included.
  - Waveshare 26184: per its drawing, a 15-pin board connector, but only a 22→15 cable (Pi 5 / Zero) in the box. The Pi 4B would need a 15→15 cable.
- **Mechanical fit:** both boards are 25 × 24 mm with the same hole pattern. The shop's "26 × 25" for the SEN0634 is wrong (`cad/reference/cam_specs.pdf`). Either fits the existing pocket and keeps the 165 mm baseline.
- **If colour is wanted later**, it doesn't have to replace a tracking camera: an IMX219 as a third camera on the idle Pi Zero W (its 22→15 cable fits the Zero) gives colour stills, recordings and slow colour checks, and leaves the tracking pair untouched.
