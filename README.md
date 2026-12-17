# LLTS

Two Raspberry Pis track a ping pong ball in 3D and steer a laser onto it with a pair of galvanometer mirrors. At **14.5 m/s**, the ball travels its own 40 mm diameter in **2.8 ms**. To keep up, the tracker predicts where the ball will be when the mirrors respond.

<p align="center">
  <img src="docs/images/dual-tracker-throw.gif" width="864" alt="A dark ping pong ball flies to the right, bounces and returns to the left. The red laser spot follows it and briefly separates at the bounce.">
</p>
<p align="center"><sub>Slow motion · 17 December 2026 · The red spot is the physical laser on the ball and wall.</sub></p>

[How it works](#how-it-works) · [Try it offline](#try-it-offline) · [Run the rig](#run-the-rig) · [Calibration](calib/README.md)

## Live results

The tracker followed the throw above for **0.35 s**, including one bounce. The horizontal galvo command briefly reached its 10 V limit as the ball reversed direction. You can see the spot separate from the ball near the right edge, then catch up on the return.

| Measurement | Previous throw | Throw above |
|---|---:|---:|
| Reported top speed | 14.3 m/s | 14.5 m/s |
| First primary camera detection to first completed galvo command | 47.7 ms | 56.4 ms |
| Galvo commands per second during comparable flight | 374 | 458 |
| Median interval between commands | 2.74 ms | 2.35 ms |
| Estimated median distance from ball center, outbound | 16.3 mm | 7.6 mm |
| Estimated median distance from ball center, return | 7.1 mm | 4.3 mm |

The new run used adaptive prediction and a faster mirror calculation. It issued **22% more commands per second** during comparable flight. Initial acquisition took longer because the first plausible stereo match used a primary camera observation that was already 27.9 ms old, beyond the 25 ms limit.

<details>
<summary>How we compared the throws</summary>

We aligned the last throws from the 17:22 and 17:42 runs on 17 December 2026 at the change of direction in camera B. Command rates cover the same window from 85 ms before to 180 ms after the bounce. We measured outbound error from 85 ms to 20 ms before the bounce and return error from 25 ms to 180 ms after it.

We estimated beam position from the logged targets, DAC limits, calibration and measured mirror response. We compared it with stereo observations inside the galvo's reach. These estimates exclude the reversal and cannot establish continuous laser contact. The two throws followed different paths.

</details>

## How it works

The [dual-rate tracker](docs/dual-rate-pipeline.md) runs each camera at the rate that suits its job. Both cameras use OV9281 monochrome global-shutter sensors with 2.85 mm f/2 lenses, mounted 165 mm apart.

| Role | Processor | Camera settings |
|---|---|---|
| A · Find the ball and follow it | Raspberry Pi 4B | [`acam.c`](tools/track/acam.c) searches 1280 × 800 frames at 100 fps, then reads a band around the ball at up to 400 fps by default. |
| B · Confirm the match and follow it | Raspberry Pi 3B | [`fastcam.c`](tools/track/fastcam.c) reads a band of the 640 × 400 sensor mode at 300 fps. It starts with 64 rows for the search. |

```mermaid
flowchart LR
    A["Camera A · Pi 4B"] -->|Local detections| F["3D tracking and prediction · Pi 4B"]
    B["Camera B · Pi 3B"] -->|UART or UDP| F
    F -->|Search windows| A
    F -->|Search windows| B
    F --> D["GP8403 DAC"] --> G["Analog stage and XY galvo"]
```

1. **Find the ball.** Each Pi [detects dark regions](tools/track/det3.h) against a continuously updated background. A candidate in camera A tells camera B where to search along the corresponding line in its image.
2. **Estimate motion.** A shared 10 Hz pulse puts both cameras on one timebase. Camera B locks to the pulse. Camera A timestamps its exposures against it. The [3D extended Kalman filter](tools/track/dual_core.py) uses each observation at its own exposure time to estimate position, velocity and acceleration.
3. **Aim ahead.** The [controller](tools/track/follow3d_dual.py) accounts for calculation time, the DAC write, the measured mirror delay and half the recent interval between writes. It can issue commands between camera frames. The default minimum interval between attempts is 1 ms.
4. **Handle a bounce.** When both cameras support a reversal, the filter updates its velocity estimate so it can follow the return flight.

The calibration files use older camera names. **Tracker A is calibration B**, and **tracker B is calibration A**. The [calibration guide](calib/README.md) covers the coordinate system and saved fits.

<p align="center">
  <img src="docs/images/head-laser-on.jpg" alt="Printed head with the laser hitting the galvo mirrors" width="44%">
  <img src="cad/head-mount/preview_top_fov.png" alt="Camera fields of view in blue and galvo scan cone in red" width="54%">
</p>

The [3D-printed head](cad/head-mount/README.md) holds the cameras, laser and mirrors. A two-channel GP8403 I²C DAC drives an [LM324 analog stage](docs/galvo-analog-stage.md) that converts 0–10 V to ±5 V for the galvo drivers.

## Try it offline

From the repository root, use Python 3 with NumPy. The tests and simulator run without cameras or a laser. The detector replay test also uses a C compiler when available.

```sh
python3 tools/track/test_dual.py
python3 tools/track/sim_dual.py --fast-aim --quiet
```

The [simulator](tools/track/sim_dual.py) generates camera observations with noise, missed detections, distractors and an occlusion. It reports how far the predicted aim lies from the simulated ball.

## Run the rig

> [!WARNING]
> **The laser stays on by default**, including during startup, acquisition and lost tracking. Keep people out of the entire beam area. The startup scan moves the beam across a grid. `--no-aim` alone stops galvo motion but leaves the laser on.

The [launcher](tools/track/start_dual.sh) expects an up-to-date checkout at `~/llts` on both Pis, GCC on both, and Python 3 with NumPy on the Pi 4B. Check the SSH aliases `pi4` and `pi3`, the addresses in the launcher and [fastcam.sh](tools/track/fastcam.sh), and the tracker's `--peer-host` setting for your network. The Pis exchange detections over a 3 Mbaud UART with UDP backup. See the [hardware and wiring notes](docs/hardware-setup.md) for setup.

### Camera check

Run this from the repository root on the host computer to disable galvo motion and keep the GPIO-controlled laser off.

```sh
./tools/track/start_dual.sh --no-aim --laser-switched
```

### Live tracking

The filmed throw used the experimental fast acquisition mode.

```sh
./tools/track/start_dual.sh --fast-aim
```

The launcher stops previous tracking processes, builds the camera programs if needed and starts the sync pulse. The tracker loads [the base calibration](calib/galvo-2026-12-15d-fast/), scans a 7 × 7 grid to update the calibration, learns the background and measures mirror delay. Keep the ball out of view until **TRACKING** appears. Press **Ctrl+C** to stop.

| Option | Effect |
|---|---|
| `--fast-aim` | Allows a fresh, close stereo match of plausible ball size to start aiming immediately. The first fix uses position, the second distinct observation adds velocity, and the third adds acceleration. Omit for normal confirmation. |
| `--laser-switched` | Switches the laser on for calibration, delay testing and active aiming. |
| `--aim-us 1500 --fixed-hold` | Restores the previous 1.5 ms minimum period and fixed prediction timing for comparison. |
| `--duration 30` | Stops after 30 seconds of tracking. |
| `--snap` | Saves camera A image data for [detector inspection](tools/track/snap_view.py). |

### Logs and replay

The Pi 4B writes each run to `~/runs/`. Files with the same `follow3d_dual_<timestamp>` prefix contain frame and filter data (`.csv`), raw camera reports (`_lines.txt`), galvo commands and timing (`_moves.tsv`), and startup and tracking events (`_console.log`). The console log identifies the matching `recal_<timestamp>/` directory.

To [replay a run](tools/track/replay_dual.py) offline, copy its CSV, raw camera reports and calibration directory into one folder. The example uses the filmed run. Recordings are local and excluded from Git.

```sh
d=recordings/track_20261217_174227
python3 tools/track/replay_dual.py "$d/follow3d_dual_20261217_174227.csv" \
  --calib "$d/recal_20261217_174232" --fast-aim --coverage
```

## Further reading

- [Dual-rate pipeline and experiments](docs/dual-rate-pipeline.md) · [Detector development](docs/detection-dev.md) · [Galvo wiring investigation](docs/galvo-horizontal-axis.md)
- [Camera and galvo calibration](docs/calibration.md) · [Calibration files](calib/README.md) · [Head CAD and print files](cad/head-mount/README.md)
- Earlier experiments with [sensor cropping](docs/test-reports/crop-evaluation.md), [frame synchronization](docs/test-reports/frame-sync-2026-11-03.md) and [crop tracking](docs/test-reports/crop-tracking-2026-12-02.md)

<details>
<summary>Earlier camera and detector tests</summary>

<p align="center">
  <img src="docs/images/throw-tracked.gif" alt="Single-camera throw with a software crosshair" width="49%">
  <img src="docs/images/throw-tracked.png" alt="Every third frame of the throw with the tracked path" width="49%">
</p>

In this 250 fps replay, the [single-camera tracker](tools/track/track.c) detected the ball in all 51 frames in which it was visible.

<p align="center"><img src="docs/images/fps-vs-rows.png" alt="Sensor frame rate against rows read" width="75%"></p>
<p align="center"><img src="docs/images/latency-chain.png" alt="Time from end of exposure to detection packet in the crop experiment" width="100%"></p>

</details>

## Team

Tom Schmidt-Ott (Electrical Engineering and Information Technology), Tim Sindelar (Computer Science) and Hannes Sobottka (Physics), ETH Zurich.

## License

[MIT](LICENSE)
