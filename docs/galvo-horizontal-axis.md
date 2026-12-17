# Galvo: the horizontal axis is unstable (open, 2026-12-17)

**Update 2026-12-17 afternoon: loose wiring, much better after rewiring.** Tests from a cold start showed the jumps and the drift on **both** mirrors at the same moment, by the same amount, in both cameras. Tapping the wires to the galvo drivers' inputs moved the mirrors, and so did clipping a scope's ground onto the common ground. After several wires were replaced, the same tests showed no jumps. Details and numbers: "Tests 2026-12-17 afternoon" at the end. The rest of this page is what was known before.

The horizontal mirror doesn't always land in the same place for the same DAC code. It wanders after a rest, jumps on its own, and for minutes at a time takes a "bad state" with a different gain. The vertical mirror shows none of this. The cause is not known.

The start-up recalibration absorbs whatever state the axis is in when the tracker starts. A change during a run still moves the aim, and the bad state gets the start-up recal rejected.

## Signal path

Only the parts on this path can be specific to the horizontal axis:

| Stage | Horizontal mirror | Vertical mirror |
|---|---|---|
| DAC (GP8403, I2C 0x5F, on the Pi 4B) | **channel 1** | channel 0 |
| Analog stage (LM324, [galvo-analog-stage.md](galvo-analog-stage.md)) | op-amp **C**: pins 10 (+), 9 (−), 8 (out), its Ra/Rb/Rc/Rf and the pull-down Rp to −12 V | op-amp B: pins 5, 6, 7 |
| Galvo driver | the lower mirror's driver input and output stage | the upper mirror's |
| Galvo | M1, the lower mirror (`tools/stereo/galvo.py`) | M2, the upper mirror |

Shared by both axes, and so unlikely to be the cause: the 5 V reference (MB102, op-amp A), the ±12 V supply, the I2C bus and the Pi.

The analog stage doc names channel 0 "X" and channel 1 "Y". The galvo fit ([calibration.md](calibration.md)) shows that channel 1 drives the lower mirror, which scans horizontally.

## What it does

| Behaviour | Measured | Source |
|---|---|---|
| **Wander after a rest** | After the galvo was parked ~12 min: ±8 px in the first 2 s of motion, a ±2 px plateau until ~18 s, under 0.5 px after ~30 s (against the state after 60 s). Older campaign grids showed up to ±20 px in the first ~13 s. | warm-up probe 2026-12-17; grid campaigns 12-15, 12-16, 12-16b |
| **Jumps at rest** | Parked at 5/5 V after the probe, the axis jumped on its own after ~45 s: +27 px at the centre code, +5 to +15 px at the other codes, growing. Not a pure offset: the shift depends on the code and is largest at the centre. | warm-up probe 2026-12-17 |
| **Jumps during scans** | +48 px for ~2 s during the start-up scan (recal rejected by the drift check). Sudden ~16–20 px jumps in campaign grids; the corners of the test rectangle jump. | run 2026-12-16 22:15; grid campaigns |
| **Different gain between starts** | Two starts a minute apart: −62.6 and −51.5 px/V horizontally (camera B). The vertical axis gave −67.9 and −67.8. Within one start the axis held: two passes of the grid within 1.5 px. | live starts 2026-12-16 |
| **"Bad state"** | For minutes at a time the horizontal gain fits 0.025–0.027 rad/V instead of 0.029–0.034. The response is S-shaped, with a ~20 px step between DAC 4 and 5 V on channel 1. Held-out codes miss by 4–6.5 mrad, and the recal is rejected (limit 4 mrad). 00:52–01:57 on 12-17: 19 of 32 fitted scans were in it, 17 of them rejected. No scan in the normal state was rejected for its fit; 3 failed the drift check. | paired recal sessions 2026-12-17 |
| **Slow drift between starts** | Over 12 minutes of alternating starts, the horizontal offset went from 4.250 to 4.185 V. Accepted start-up recals from separate starts aimed 0.5–7.4 mrad apart. For scale: 0.3 mrad is about 0.8 mm at the wall. | start-up comparison 2026-12-16/17 |

Both cameras see the same movements, so the mirror really moves; it is not a camera effect.

The bad state is not caused by a short warm-up. In paired sessions, scans after 3–10 s and after 20 s of warm-up were in it alike. Once, after a 10 min rest, it ended between 20 and 30 s of warm-up. Starting again usually helps within a few minutes.

Normal galvo behaviour is not part of this problem. The hysteresis (±1–2 mrad half-band, approach from 0.5 V below) and the repeatable ±2 mrad linearity wave are in the galvo model ([calibration.md](calibration.md)).

## What it costs

- **Rejected start-ups.** In the bad state the start-up recal is rejected and the tracker stops. The user has to start again.
- **A 20 s warm-up at every start after a rest.** It exists only because of the wander after a rest. A start within 3 min of the last one takes 10 s ([dual-rate-pipeline.md](dual-rate-pipeline.md), "Shorter start-up").
- **Aim errors during a run.** A jump during tracking moves the aim by the size of the jump until the next start. Nothing corrects it while running.

## Hypotheses

None is confirmed. The facts that any explanation must fit: the problem is on the horizontal axis only, it includes sudden jumps (not just slow drift), the bad state has a step near the centre of the range, and the jump at rest was largest at the centre code.

1. **Crossover distortion in op-amp C.** DAC 5 V is 0 V at the stage's output, the galvo's centre. The LM324's output stage has a dead zone where it changes from sourcing to sinking current. The pull-down Rp to −12 V is there to move that point out of the range. If channel C's Rp is missing, the wrong value, or loosely seated (breadboard), the dead zone sits near 0 V output. That would give a step between DAC 4 and 5 V, and a loose contact would make it come and go. This fits the step and the large jump at the centre code. It does not obviously explain the slow wander after a rest.
2. **A loose contact somewhere else on channel 1's path**: DAC channel 1's terminal, Ra/Rb/Rc/Rf of op-amp C, the wire to the driver's input, or the driver's signal ground. That would fit the jumps and the on/off nature of the bad state.
3. **The horizontal driver or galvo itself**: a thermal effect in its position sensor or servo, or a fault in that driver. This would fit the wander after a rest. It fits the step near the centre less well.

These can also combine. For example, a thermal wander in the driver plus an intermittent contact in the stage.

## Tests to find the cause

Hands on the hardware:

1. **Check channel C's parts.** Is Rp (pin 8 → −12 V) fitted, the right value, and firmly seated? Are the other resistors on pins 8, 9, 10 seated? Compare with channel B.
2. **Measure pin 8 while sweeping DAC channel 1 slowly from 3 to 7 V.** A multimeter in steps of 0.1 V is enough; a scope is better. Look for a step or flat spot near 0 V output (DAC 5 V). Repeat on pin 7 (channel 0) for comparison.
3. **Log pin 8 at a fixed code** (DAC 5 V) while the camera watches the spot. If the spot jumps and pin 8 doesn't, the fault is after the analog stage, in the driver or galvo. If pin 8 jumps with it, the fault is in the DAC or the stage.
4. **Swap the stage outputs at the driver inputs**, so that op-amp B drives the horizontal driver. If the problem moves to the vertical axis, it is in the DAC or the stage. If it stays on the horizontal axis, it is in the driver or the galvo. The tracker assumes channel 1 = horizontal: use a test script for this, not the tracker, and swap back before tracking.
5. **Compare the two drivers' temperatures** after a few minutes of warm-up motion.

From software only, possible now (with the cameras and the laser):

6. **Warm up with the vertical axis only** and watch the horizontal axis's spot. If the horizontal axis still settles, the wander comes from something both axes share (supply, driver board temperature), not from the horizontal axis's own motion.
7. **Hold a fixed code for 30–60 min** and log the spot position, to count jumps and bad-state periods and see whether they line up with anything (time since start, temperature, laser or camera activity).

## Where the data is

- Start-up recals, accepted and rejected: `~/runs/recal_<time>/` on the Pi 4B (stereo.json, galvo.json, spots.csv, report.txt).
- Run with the +48 px jump: `recordings/track_20261216_221503`.
- Summaries in [dual-rate-pipeline.md](dual-rate-pipeline.md): "The galvo's horizontal axis is not stable" and "Shorter start-up (2026-12-17)".

## Tests 2026-12-17 afternoon

Rig pointed at a wall ~0.91 m away. Measured with `rpicam-raw | spotd` (tools/stereo/fastrig.py) at 1280x800, ~130 fps, on one or both cameras. Camera B sees about 68 px per DAC volt on both axes, and 1 px is about 1.05 mrad. Data, scripts and plots: `recordings/galvo-cold-2026-12-17/` (ignored by Git).

**Before the rewiring** (galvo rested for hours, then 5 min):
- The bad state didn't show up. The horizontal gain held at -68.7 to -69.3 px/V over 10 min, with no step between DAC 4 and 5 V. Only the known +-2-3 px linearity wave remained, and the vertical axis has it too.
- **The jumps and the drift were common-mode.** At DAC 5/5 V the spot drifted +9 px within 30 s, and both axes moved by the same amount (+8.82 / +8.75 px). In the first sweep the horizontal axis dropped 7 px while it was moving. The vertical axis dropped 8 px at the same moment, although its channel was held at 5 V. With both cameras running (run2), steps of -8 and +12 px matched within 0.3 px between camera A and camera B, and between u and v. So the mirrors really moved, both of them, by about 0.12-0.18 V at the galvo inputs.
- Clipping the scope's ground onto the common ground made the mirrors move audibly. Tapping the wires to the drivers' inputs moved them too.

The cause therefore sat on something shared by both axes (GND, V_ref, supply or their contacts), not in channel 1's own path. The horizontal-only gain changes and the bad state from before may have been the same loose contacts acting on one channel. They didn't show up in any test today.

**After the rewiring** (several wires replaced; both Pis power-cycled):
| | before (run2) | after (run3) |
|---|---|---|
| sudden jumps in 2.5 min of sweeps | -8 and +12 px steps, 4-9 px glitches | none; largest 1.5 px, in the first sweep |
| drift over the run | ~20 px peak to peak | +1.3 to -0.8 px, smooth |
| horizontal / vertical gain (camera B) | 68.2-68.9 / 66.3-67.2 px/V | 67.45-67.69 / 66.2-66.5 px/V |

The gains changed slightly with the new wiring, so the stored galvo calibration is a little off. The start-up recal absorbs that.

Six tracker starts in a row (1-2 min apart, warm-up alternating 10 s and 0 s) were all accepted. The spot for the same code agreed within +-0.35 px between starts, with one at -0.7 px. Before, two starts a minute apart had differed in horizontal gain by 18 %.

**Warm-up after the rewiring.** Back-to-back 7x7 grids from rest: the first pass without warm-up was within 0.44/0.37 px (~0.6 mrad) of the warm state after 11 min of rest, and within 0.55/0.31 px after 2 min of rest. That dropped to ~0.2 px after ~8 s. The tracker's start-up warm-up is therefore off by default now ([dual-rate-pipeline.md](dual-rate-pipeline.md), "No warm-up after the rewiring"). Five live starts in a row aimed 0.07-0.45 mrad apart, except one at 0.7-1.2 mrad. That one sat 0.5-0.6 px off on both axes, so a small common-mode shift remains.

**Still open:** whether the bad state and the large jumps are really gone over longer runs (today's tests cover about 25 min of motion). Also open: which of the replaced wires carried the fault.
