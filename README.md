# LLTS

Low-latency laser tracking of a ping pong ball. Two synchronised global-shutter cameras find the ball, stereo triangulation gives its 3D position, and an XY galvo steers a laser onto where the ball will be when the mirrors get there.

**Status:** work in progress, actively developed. The parts below run and are measured; we are now joining them into one closed loop.

<p align="center">
  <img src="docs/images/head-laser-on.jpg" alt="Printed head with the laser hitting the galvo mirrors" width="44%">
  <img src="cad/head-mount/preview_top_fov.png" alt="Top view of the head model with camera fields of view and galvo scan cone" width="54%">
</p>
<p align="center"><sub>Left: the printed head with the laser on the galvo mirrors, cameras at both ends; behind it the galvo drivers, the Pi 3B and the Pi Zero W. Right: the same head in the model, seen from above, with the two camera fields of view (blue) and the galvo's ±30° scan cone (red).</sub></p>

## Hardware

| | |
|---|---|
| Cameras | 2 × OV9281, 1280×800 mono, global shutter, 2.85 mm f/2 |
| Compute | Raspberry Pi 4B (camera B, main loop, drives the galvo DAC), Raspberry Pi 3B (camera A); a Raspberry Pi Zero W was camera B before |
| Beam | XY galvo with drivers, laser module |
| Galvo drive | GP8403 2-channel I2C DAC, LM324 stage mapping 0–10 V to ±5 V, separate 5 V reference |
| Sync | 10 Hz hardware PWM from the Pi 4B to both Pis, one wire |
| Link | UART between the Pis (GPIO14/15 crossed), 3 Mbaud, carries camera A's detections |
| Mount | parametric OpenSCAD, 3D-printed, press-fit, no screws |

## Architecture

```mermaid
flowchart LR
    S(["10 Hz sync pulse"]) -.-> A & B
    A["Cam A + Pi 3B<br/>crop window, detect"] --> T
    B["Cam B + Pi Zero W<br/>crop window, detect"] -- "UART" --> T
    T["stereo triangulation<br/>3D position"] --> K["track filter<br/>+ predictor"]
    K --> D["DAC → ±5 V stage<br/>→ galvo"] --> L(["laser on the ball"])
```

- **Small window, high frame rate.** The predictor moves a crop window on each sensor (over I2C, while streaming), so only the rows around the ball are read. That takes the OV9281 from 138 fps to 679 fps (128 rows) or over 1000 fps (64 rows).
- **One timebase.** Both sensors are phase-locked to the same pulse, so frame *n* on both cameras is the same instant, which is what makes the triangulation valid for a fast ball.
- **Detection next to the sensor.** Each Pi detects in its own image and sends only coordinates. Detection is algorithmic today (threshold against a learned empty-scene map, blob fill, centroid, search window around the prediction). Once detection moves onto an FPGA that reads the sensor directly, it may be replaced by a small neural net.
- **Aim ahead.** The predictor leads by the latency of the whole chain.

Details: [system architecture](docs/system-architecture.md).

## Results

### Tracking

<p align="center">
  <img src="docs/images/throw-tracked.gif" alt="Throw at 250 fps with the tracker's crosshair" width="49%">
  <img src="docs/images/throw-tracked.png" alt="Every third frame of the throw overlaid, with the tracked path" width="49%">
</p>

A throw at 250 fps, replayed through the current [`track.c`](tools/track/track.c). The object is found in all 51 frames it is in view, and the tracker ignores its shadow. In a 1000-frame hand-held recording it holds the object in 999 frames.

### Frame rate and latency

<p align="center"><img src="docs/images/fps-vs-rows.png" alt="Frame rate against rows read" width="75%"></p>
<p align="center"><img src="docs/images/latency-chain.png" alt="Latency from end of exposure to detection packet" width="100%"></p>

Measured on the Pi 3B: pixel-exact windows, 0 dropped frames in 4000 down to 64 rows, and a moved window lands exactly two frames later every time. [Report](docs/test-reports/crop-evaluation.md)

### Camera sync

<p align="center"><img src="docs/images/frame-sync.png" alt="Phase error per frame and camera-to-camera offset" width="100%"></p>

Free-running, the two cameras were half a millisecond apart. Locked, they sit within one sensor line (8 µs) of each other, with no dropped frames. On a randomly flashing screen, 60 of 61 flashes landed in the same frame on both cameras. [Report](docs/test-reports/frame-sync-2026-11-03.md)

### Calibration

<p align="center">
  <img src="docs/images/calibration-views.jpg" alt="Calibration views with detected corners" width="56%">
  <img src="docs/images/distortion-map.png" alt="Lens distortion map" width="42%">
</p>

Automatic capture from a tablet checkerboard, 60 views, 0.148 px reprojection error. Measured field of view 66.7° × 44.8°. [Report](docs/test-reports/test-results-2026-11-02.md)

The full plan for stereo, galvo and real-time calibration: [calibration](docs/calibration.md). **Which calibration is in use, how to load it and how to redo it: [calib/README.md](calib/README.md).**

### Beam and mount

The DAC scripts already draw circles, squares and text with the galvo, with hard voltage caps and slew limits to protect the mirrors ([`tools/dac/`](tools/dac/), [analog stage](docs/galvo-analog-stage.md)). Driven from the Pi 4B through the ±5 V stage, the galvo draws its largest square (±5 V on both axes) at 11 laps/s. The head is modelled with the camera fields of view and the ±30° scan cone, so none of them touch the frame ([CAD](cad/head-mount/README.md)).

<p align="center">
  <img src="cad/head-mount/preview_front.png" alt="CAD model of the head" width="54%">
  <img src="docs/images/electronics-bench.jpg" alt="Analog stage on the breadboard, 5 V reference and ±12 V supply" width="44%">
</p>

## Stereo tracking pipeline (current)

What runs today: both cameras find dark objects, the Pi 4B triangulates them and aims the laser at the object in 3D. Full frames (640×400 at 100 fps), no crop window and no predictor yet.

```mermaid
flowchart LR
    P(["10 Hz pulse<br/>Pi 4B GPIO18"]) -.-> A & B
    A["Camera A + Pi 3B<br/>aimcam: dark blobs,<br/>laser spot"] -- "UART 3 Mbaud<br/>(UDP as backup)" --> F
    B["Camera B + Pi 4B<br/>aimcam"] -- "pipe" --> F
    F["follow3d.py (Pi 4B)<br/>pair frames, match blobs,<br/>triangulate"] --> G["aim: two-mirror model<br/>→ DAC codes"] --> D(["GP8403 → galvo<br/>laser on the object"])
```

**Every frame**
1. **Detect** ([`aimcam.c`](tools/track/aimcam.c), on both Pis). The OV9281 at 640×400 and 100 fps, its frames locked to the shared pulse ([`framesync.h`](tools/track/framesync.h)). The detector is [`track.c`](tools/track/track.c)'s rule (`-T`): a pixel is dark below 50 % of its learned background, and a blob must have at least 300 such pixels. Since 2026-12-01 it runs as `-V 2`, which adds:
   - the background under the parked laser is estimated from the wall around it instead of being switched off;
   - blobs over 3000 px (hands) are rejected;
   - a blob next to the laser needs only 150 px;
   - a second pass finds the very dark ball where it touches a shadow;
   - a third pass catches a fast ball smeared into a streak.

   [Detection notes](docs/detection-dev.md) explain each change, with the recorded data and the results. aimcam reports the 5 darkest blobs and the laser spot as one text line per frame.
2. **Send.** The Pi 3B sends its line over the UART with a checksum (`-t`), and over UDP as a backup (`-u`). The Pi 4B uses whichever copy arrives first ([`stereo_pair.py`](tools/track/stereo_pair.py)). Frames are paired by their sync label: frame *m* after the same pulse edge.
3. **Match** ([`follow3d.py`](tools/track/follow3d.py)). Every A×B blob pair is undistorted and triangulated with the stereo calibration ([`tools/stereo/stereo.py`](tools/stereo/stereo.py)). The object is the pair whose rays meet best, subject to:
   - ray gap ≤ 10 mm and epipolar error ≤ 6 px;
   - depth between 0.2 and 6 m;
   - close to the last position.

   A blob seen by only one camera, such as a shadow or a hand, can't form a consistent pair.
4. **Aim.** The galvo model ([`tools/stereo/galvo.py`](tools/stereo/galvo.py)) gives the mirror angles for that point. These become DAC codes, using the hysteresis side of the move. The galvo moves at most 1 V per frame, in 0.1 V ramp steps.

**At start**
- *Galvo zero.* The laser may not sit exactly as it did during calibration, so the galvo visits a 3×3 grid of codes. Both cameras find and triangulate the spot at each code. The two galvo offsets are re-fitted from these spots (step 3 of [calibration.md](docs/calibration.md)). The fit is accepted if every spot is explained to within 6 mrad; otherwise the calibration's offsets are kept.
- *New background* in both cameras, with the galvo parked at the centre. Keep the object out of view for about 1.5 s.

**Latency** (2026-12-01)

| | |
|---|---|
| Frame start → pair ready on the Pi 4B | 7.0 ms median, 7.6 ms max (exposure 9.6 ms of the 10 ms frame) |
| Matching, aim solve, galvo move (1 V) | 1.1 ms, 0.1 ms, ≈ 2.6 ms |
| Camera B vs camera A exposure | +38 µs. Measured optically with [`sync_check.py`](tools/track/sync_check.py), the laser spot swept past both cameras. It was +160 µs before; the Pi 4B's sync target is now shifted −160 µs (`aimcam -O`). |
| Pi 3B → Pi 4B line | UART 0.7 ms one way, no damaged lines. WiFi averaged 3.7 ms with spikes of tens of ms. |

### Running it

Calibration: `calib/galvo-2026-11-30-fast` (stereo + galvo); see [calib/README.md](calib/README.md) for its status and how to make a new one. Laser safety: the beam scans the zero grid at start and then follows the object, so keep faces out of the galvo's range.

1. After a reboot only: start the sync pulse on the Pi 4B.
   ```
   ssh tom@192.168.1.88 "sudo ~/llts/tools/sync/pulse.sh"
   ```
2. Start camera A on the Pi 3B. The argument is the run time in seconds; 0 runs until stopped.
   ```
   ssh tom@192.168.1.94 "setsid nohup ~/llts/tools/track/aimcam3d.sh 900 > /dev/null 2>&1 < /dev/null &"
   ```
3. Start tracking on the Pi 4B. It runs the galvo zero, learns a new background, then follows until Ctrl+C (or `--duration S`). `--no-aim` holds the galvo still.
   ```
   ssh -t tom@192.168.1.88 "cd ~/llts/tools/track && python3 follow3d.py"
   ```
4. Stop: press Ctrl+C in the tracking window, which parks the galvo at 5/5 V. Then stop camera A:
   ```
   ssh tom@192.168.1.94 "pkill -x aimcam"
   ```

**Output** (in `~/runs` on each Pi)
- `follow3d_<time>.csv` (Pi 4B): one row per frame pair, with both cameras' blobs, the 3D point, ray gap, epipolar error, DAC codes, the laser spot in 3D and its miss, processing time and lag.
- `galvo_zero_<time>.json`: the re-fitted offsets.
- The summary line at the end counts pairs, matches, galvo moves, and which link brought camera A's frames.

### Recorded frames, for working on the detector

Every frame that differs from the background is saved:
- **Changed pixel:** more than 25 grey levels from its background. Bright background areas and the laser spot's surroundings don't count.
- **Saved frame:** at least 300 changed pixels. Set this with `aimcam -D diff,min_px`.

Each run writes one folder per camera: `~/runs/frames_<time>_B` on the Pi 4B and `~/runs/frames_<time>_A` on the Pi 3B. Each folder holds:
- `<seq>.pgm` (640×400) for each saved frame;
- `bg_<seq>.pgm` for every background learned;
- `index.txt`: one line per frame with the changed pixels, the background used, and aimcam's full result for that frame. Frames of the two cameras pair by `m` and `edge_rt_us`.

A writer thread saves the frames from a 512-frame RAM queue, so recording never delays tracking. The 3B's SD card keeps up with about 22 frames/s and the 4B's with about 80. A throw fits in the queue; a scene that stays busy drops frames and counts them. Each run is capped at 2000 MB per camera (`-X`). `follow3d.py --no-record` turns recording off on the Pi 4B.

Replaying the detector exactly as it ran:
```
./aimcam -T -P frames_<time>_B/bg_<seq>.pgm frames_<time>_B/0*.pgm
```
Copying a run to a PC:
```
scp -r "tom@192.168.1.88:runs/frames_*_B" "tom@192.168.1.94:runs/frames_*_A" .
```

### Setup and checks

- **UART.** Both Pis need `enable_uart=1` and `dtoverlay=disable-bt` in `/boot/firmware/config.txt` (Bluetooth off, PL011 on GPIO14/15), and no `console=serial0` in `cmdline.txt`. Test the link with [`uart_check.py`](tools/track/uart_check.py): `echo` on one Pi, `ping` on the other.
- **Build** on both Pis: `gcc -O3 -Wall -pthread -o aimcam aimcam.c -lm` in `tools/track`.
- **Pi 4B Python:** numpy, plus `tools/stereo`, `tools/dac` and `calib/` next to `tools/track`.
- **Sync check.** Run the Pi 3B's aimcam with `-e 10 -k 1 -t /dev/ttyAMA0 -u 192.168.1.88:5005`, then [`sync_check.py`](tools/track/sync_check.py) on the Pi 4B. The galvo sweeps the laser spot for about a minute.
- **Don't write to the SD card from a loop that has to be fast.** A busy card can block any writer for over 100 ms. This is why the frame recorder, the CSV log and the galvo position file are written from background threads, and why the Pi 3B's aimcam log is in `/dev/shm`.

## Repo layout

```
docs/          architecture, analog stage, setup notes, test reports, figures (make_figures.py)
tools/crop     sensor window over I2C        tools/sync    camera frame sync, flash test
tools/calib    live view and calibration     tools/track   stereo tracker (aimcam, follow3d), checks
tools/dac      DAC driver, galvo patterns    tools/stereo  stereo and galvo models, calibration fits
cad/           head mount (OpenSCAD, STL, 3MF)
calib/         calibration data per camera and rig, guide in calib/README.md
```

Some setup notes are in German; the reports are in English.

## Team

First-semester students at ETH Zurich: Tom Schmidt-Ott (Electrical Engineering and Information Technology), Tim Sindelar (Computer Science), Hannes Sobottka (Physics).

## License

[MIT](LICENSE)
