# IMX219 or a second OV9281: every reason, for and against (2026-12-08)

This compares the two replacement candidates for the dead camera:
- **IMX219:** a Waveshare colour IMX219 board, 79.3° (SKU 26184), CHF 26.90 at [Bastelgarage](https://www.bastelgarage.ch/8mp-imx219-kamera-79-3-fov-fur-raspberry-pi-5).
- **OV9281:** another DFRobot mono global-shutter board, the same model as the surviving camera, CHF 28.90 at [Bastelgarage](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-kamera-79-fov-fur-raspberry-pi-4b-5).

It builds on [Replacement camera for tracking rig.md](Replacement%20camera%20for%20tracking%20rig.md), [dual-rate-pipeline.md](../docs/dual-rate-pipeline.md), [detection-plan.md](../docs/detection-plan.md) and [detection-dev.md](../docs/detection-dev.md). Numbers marked *(est.)* are my arithmetic or physics estimates, not measurements.

## Short answer
**The IMX219 is better at finding the object.** It is not better at following it fast. For finding, it brings a second, independent cue: colour. Colour separates the ball from the things that cause today's false and missed detections: shadows, hands, the person holding the string, the laser's glare and lamp flicker. It also gives more pixels on a distant ball in its whole-frame mode.

**The OV9281 is better at everything after that.** It has a global shutter and gets about 3–5× more light per pixel *(est.)*. Its high-frame-rate band mode is proven, it has a hardware trigger, and it runs the existing code and data with no new work.

**One condition decides it: colour only helps if the object has a colour.** The current target is a *dark* ball, and black has no colour. If the object can be a saturated, preferably fluorescent colour, the IMX219 is the stronger pick. If it must stay a black ball, most of the colour advantage disappears. In that case a second OV9281 (perhaps with 850 nm light) is the better buy.

## Roles: what the new camera would actually do
In the current layout ([dual-rate-pipeline.md](../docs/dual-rate-pipeline.md)):
- **Camera A** is `acam` on the Pi 4B. It runs full-resolution whole frames at 100 fps (SLOW) to find the object, then a band at ~805 fps (FAST) to follow it.
- **Camera B** is `fastcam` on the Pi 3B: a band of the 640×400 mode at 400 fps.
- **Acquisition today:** camera A searches whole SLOW frames and each blob becomes a candidate. Camera B puts its band on that blob's view ray. If camera B sees a blob at the same 3D point in 2 frames in a row, the filter starts.

The surviving OV9281 stays camera A at ~800 fps. The replacement takes camera B's role. With a second OV9281, nothing changes. With the IMX219, it is worth **reversing who finds the object**:
1. The IMX219 searches whole colour frames and proposes candidates that look like the ball (colour, size, shape).
2. The OV9281 puts its band on each candidate's ray and confirms it at high frame rate.
3. Tracking then runs as now: the OV9281 in FAST, and the IMX219 in a band at a few hundred fps.

That is a change to `dual_core.py`'s ACQUIRE / CONFIRM logic, not just a camera swap. The finding-the-object benefits below assume it.

## Why the IMX219 could find the object better

### 1. A cue the current detector does not have
Detector v3 looks only at one property: how much darker than the learned background a pixel is. Everything else that is dark against the background competes with the ball. The logs and detection notes list what goes wrong, and colour addresses most of it:

| What goes wrong today | Evidence in the repo | What colour changes | Caveat |
|---|---|---|---|
| **Shadows** join the ball or form blobs of their own | Shadows as dark as 0.4–0.5 of the wall; a single growth step merged the ball with them ([detection-plan.md](../docs/detection-plan.md)) | A shadow lowers the brightness of the wall but keeps the wall's colour. Under one lamp, a shadowed pixel has almost the same R:G:B ratios as the lit wall. A coloured ball changes the ratios. So "same hue, darker" means shadow, "different hue" means object. | Holds well under a single light type. Mixed daylight and lamps give shadows a colour cast. |
| **Hands, arms and the person holding the string** | About 4 other blobs per frame, "mostly the person holding the string" ([detection-dev.md](../docs/detection-dev.md)); hands under 3000 px still get through | Skin falls in a narrow band of hues (reddish). A green or blue ball is far from it, and so are most walls. | Clothing can be any colour. Pick a ball colour that is rare in the room. |
| **Laser glare on the ball**: 60 % of camera A's misses in the 2026-12-02 data | [detection-plan.md](../docs/detection-plan.md), status | A laser is a single wavelength. Its glow shows up strongly in one Bayer channel and weakly in the others. In the other channels the ball's outline stays as it was, so the glare can be ignored by using those channels. | The laser's wavelength is not recorded ([hardware-setup.md](../docs/hardware-setup.md) only says the galvo is for 400–700 nm and mentions 450 nm). Bayer filters leak a few to ~15 % into neighbouring channels, so a strong spot still shows. |
| **Lamp flicker (100 Hz, ±12 % at 1 ms)**: camera A missed 2 of every 4 frames in some stretches | [detection-plan.md](../docs/detection-plan.md) | Flicker scales R, G and B together, so ratios such as R/G and B/G stay the same. A colour test needs no per-frame flicker estimate. | Different lamp types in one room flicker differently. Ratios are noisy in very dark pixels. |
| **Dim wall**: at 1 ms, 77 % of the frame is too dark to detect a dark ball in front of it | [dual-rate-pipeline.md](../docs/dual-rate-pipeline.md) | A *bright* coloured ball can be found against a dark wall. Detecting darkness needs a lit background; detecting a colour does not. This turns the biggest light problem around. | Only with a bright, preferably fluorescent ball. A bright *white* ball would also help the OV9281 (see "What colour does not fix"). |
| **Motion streaks**: at 9.6 ms a thrown ball smeared into a streak only ~30 % darker than the wall | Failure mode 5 in [detection-dev.md](../docs/detection-dev.md) | A blurred coloured ball mixes its colour with the wall's. The mixture is still off the wall's hue, so the streak keeps a colour signature after its brightness contrast has nearly gone. | The signature weakens as the blur spreads. |
| **The bright disc where the galvo was parked, and laser glow in the background** | Failure mode 1 in [detection-dev.md](../docs/detection-dev.md) | The glow is the laser's colour, so it can be identified and masked by colour instead of by a fixed radius. | Same wavelength caveat as above. |

**Why that matters for finding the object.** Each false candidate costs a band move on the other camera and a CONFIRM cycle. Each one is also a chance of a wrong start. The pipeline doc already holds the galvo still after a wrong start until camera A agrees again. Fewer, better candidates mean a faster and more reliable first lock.

### 2. Colour is the strongest term in the planned blob score
[detection-plan.md](../docs/detection-plan.md) step 4 plans to score each blob with a log-likelihood ratio: one term each for area, roundness, edge sharpness, contrast and distance to the prediction. The terms are learned from labelled frames.
- The features in that list are all weak on their own. Shadows fail on darkness and edge sharpness, hands on size and shape, and each needs the others to separate.
- A saturated ball colour separates the ball from walls, shadows and skin by itself in most frames.
- With colour, the score has one strong term instead of several weak ones to combine. The ball should more often be the top-ranked blob, which is what step 4 aims for.

The same holds in 3D (step 7). When choosing which blob in camera A goes with which blob in camera B, "the colour camera's blob is ball-coloured" is a strong check. Matching size along the epipolar line is the only identity check today.

### 3. More pixels on a distant ball in whole frames
Both lenses have the same focal length, 2.85 mm: the IMX219 listing says so, and the OV9281's f ≈ 475 px at 640×400 with 6 µm binned pixels works out the same. The IMX219's pixels are smaller (1.12 µm against 3 µm), so it puts more pixels on the same angle. For a ~40 mm ball at 2.5 m *(est.; ball size inferred from "8 px across at 2–3 m" in [detection-dev.md](../docs/detection-dev.md))*:

| Camera and mode | Focal length in px | Ball diameter at 2.5 m | Frame rate |
|---|---|---|---|
| OV9281, 640×400 (fastcam today) | 475 | ~8 px | 400 fps band |
| OV9281, 1280×800 (acam SLOW) | 950 | ~15 px | 100 fps |
| IMX219, 1640×1232 binned | 1272 | ~20 px (~10 colour quads) | 41 fps official; ~80 fps in RAW8 *(est.)* |
| IMX219, 3280×2464 full | 2545 | ~41 px (~20 colour quads) | 21 fps official |

Recall in [detection-dev.md](../docs/detection-dev.md) falls from 98 % below 1 m to 87 % at 2–2.6 m, mainly because the ball gets small. In its full-resolution mode the IMX219 has roughly 2.7× the OV9281's linear resolution, even when each 2×2 colour quad is treated as one pixel. Full resolution is slow (21 fps), but finding the object is the one stage where a slow, detailed look is acceptable. The OV9281 then confirms at high frame rate.

The IMX219's field of view is slightly narrower: about 66° horizontal against about 68° for the OV9281 *(est., from sensor widths and the 2.85 mm lens)*. Close enough to cover the same wall.

### 4. Rolling shutter matters less while finding the object, and a long exposure cancels the flicker banding
While finding the object, nothing is being aimed yet, so a few milliseconds of timing uncertainty do not reach the laser.
- **Skew:** a whole binned frame reads out over ~11.6 ms (1232 rows × 9.45 µs) *(est.)*. A 2 m/s ball moves ~23 mm in that time, but it covers only ~20 rows, so its own image is sheared by well under a millimetre. Each detection gets its row's readout time.
- **Flicker banding:** a rolling-shutter camera under 100 Hz lamps normally shows bright and dark bands across the rows. With an exposure of exactly 10 ms (one full flicker period), every row integrates one whole cycle and the bands disappear. The acquisition settings should therefore use 10 ms or 20 ms exposures.
- **Colour ratios:** these cancel whatever banding remains anyway.

### 5. Checking the target's identity while tracking
During tracking the IMX219 runs a band at a few hundred fps and keeps checking that the tracked blob still has the ball's colour. That catches:
- the track sliding from the ball onto a hand that grabs it;
- the track jumping to a shadow at the edge of an occlusion;
- the track locking onto a person walking behind the ball.

The fusion already requires the camera that measures depth to agree recently before it aims. A colour check is a cheap second condition of the same kind. It is not a laser-safety system, but it makes aiming at skin less likely.

### 6. Finding the object again after a loss
The simulation in [dual-rate-pipeline.md](../docs/dual-rate-pipeline.md) includes a 0.4 s occlusion, and after every loss the pipeline goes back to finding the object from scratch. Whatever speeds up the first lock also speeds up every re-lock. While a target is lost, the colour camera can search the region where the filter predicts it will reappear, using the colour test instead of brightness alone.

### 7. Calibration and the galvo zero
`spot.h` finds the laser spot for the galvo zero and the delay test. Lamp reflections, white objects and the galvo's park glow are all bright, and the spot finder sometimes rejects the spot as "too big" ([detection-dev.md](../docs/detection-dev.md)). On a colour camera the spot is "bright *and* the laser's colour", which is a much more specific test. This also helps the hand-labelling and checking steps in [detection-plan.md](../docs/detection-plan.md).

### 8. Two different sensors fail in different ways
Two identical cameras tend to fail together: the same dim patch of wall, the same flicker phase, the same glare. A colour camera with a different pixel size and spectral response fails under somewhat different conditions. This is a weak argument on its own, but it adds to the others.

## Other reasons for the IMX219
- **A path to more resolution.** 8 MP is available whenever speed does not matter: calibration images, checkerboard detection, recordings for labelling.
- **Small savings.** It is CHF 2 cheaper, and the 79.3° board was listed as in stock on 2026-12-08.
- **Learning value.** The rig gets a real comparison between colour and mono detection on the same scene, which [detection-plan.md](../docs/detection-plan.md) currently has no way to make.
- **Wider vendor choice later.** If it works, many inexpensive IMX219 boards exist with different lenses (M12 versions, narrower FOVs).

## Reasons for a second OV9281
These are strong, and some are decisive if the ball stays black.

### Light, and the current black ball
- **About 3–5× more signal per pixel at equal exposure** *(est.)*. A 3 µm mono pixel has no colour filter. The IMX219's 1.12 µm Bayer pixel, even 2×2-binned to 2.24 µm, loses roughly two thirds of the light to its colour filter. The IMX219's back-illuminated design recovers some of that. The often-quoted ~0.2× is the pessimistic end; nothing has been measured. The rig is already light-starved at 1 ms (77 % of the frame too dark), and a darker camera makes that worse.
- **A dark ball is a brightness problem, not a colour problem.** Finding a black ball against a dim wall depends on how many photons each pixel collects against the noise (the z-score in [detection-plan.md](../docs/detection-plan.md) step 3). Mono wins that outright.

### Speed and switching speed
- **Proven ~805 fps bands and a proven switch.** `acam` changes window, frame length, exposure and gain in one group-hold write ([dual-rate-pipeline.md](../docs/dual-rate-pipeline.md)), and `fastcam` moves its band live. This is exactly the "switch to high fps" behaviour you asked for, already working.
- **The IMX219 needs new work to match:**
  - a custom kernel mode (the driver has no band mode);
  - experiments with the hold register 0x0104 or the frame-bank switching at 0x0150, neither tested on the Pi's unicam receiver;
  - window register addresses that are not public (the datasheet is under NDA).
- **Changing IMX219 driver modes restarts the stream.** That costs far more time than the 2 frames after which `acam` switches today.
- **Both cameras could run fast.** The simulation shows the gain when camera B is fast too ("Both cameras at 400 fps, 1 ms" row). Two OV9281s can both run at 800 fps if the CPUs keep up. A second OV9281 also allows camera B to switch between whole frames and bands like `acam`.

### Timing and synchronisation
- **Global shutter: one time per frame.** There is no per-row timestamp and no skew correction. The exposure-time model in [dual-rate-pipeline.md](../docs/dual-rate-pipeline.md) stays as it is.
- **Hardware trigger.** The `ov9281` overlay has an FSIN `trigger-mode`, and `camsync` phase lock already works (LOCKED, ±3 µs, [hardware-setup.md](../docs/hardware-setup.md)). The IMX219 has no trigger input; it can only be steered through its frame-length register (0x0160) or timestamped.
- **Simple flicker handling.** Flicker scaling in `det3.h` is per frame. A rolling-shutter camera at short exposure shows flicker that varies along the rows, so the scaling would have to work per row.

### Work, risk and maintenance
- **No code changes.** `fastcam.c`, `acam.c`, `det3.h`, the band-test numbers and the crop evaluation (678–1721 fps) all apply unchanged.
- **All existing data and tuning still apply.** The labelled sets, the noise model (σ² = 1 + 0.15·B fitted for this sensor), the v3 thresholds and the `detect_ref.py` checks all stay valid. The IMX219 needs new recordings, a new noise model and new thresholds.
- **No custom kernel module.** A patched `imx219.c` has to be rebuilt after every kernel update (DKMS or by hand). The `ov9281` overlay ships with the OS.
- **Interchangeable cameras.** The doc already considers swapping the roles back because the Pi 4B's camera is soft. With identical cameras that is a software change. With mixed cameras each role is tied to one sensor.
- **One spare covers both cameras.** One model to stock and to learn.
- **Lower Pi 3B load.** No colour processing; the frame bytes are the same as today. A full-width 1640-pixel IMX219 band carries about 2.5× the bytes of fastcam's 640-pixel band, and the Pi 3B already struggles (3.67 ms per v2 whole frame in [detection-dev.md](../docs/detection-dev.md)).
- **Days of work saved.** On the IMX219: a kernel mode, band moves, row timing, a colour detector, calibration and new recordings. The OV9281 needs a cable and a calibration.

### Infrared option
- **850 nm light works on the OV9281, not the IMX219.** [detection-plan.md](../docs/detection-plan.md) step 1.2 already proposes an 850 nm floodlight: invisible to people, flicker-free with a DC driver, and as strong as needed. The mono OV9281 is sensitive there. The colour IMX219 board almost certainly has an IR-cut filter *(not verified for this Waveshare board)*, so it cannot use that light.
- **The catch:** an 850 nm band-pass filter also hides the visible laser from that camera, which affects the galvo zero. Without a filter, the IR light simply brightens the wall, which is exactly the dim-wall fix.

## Side by side

| | IMX219 (Waveshare 26184) | Second OV9281 |
|---|---|---|
| Price, stock (2026-12-08) | CHF 26.90, in stock | CHF 28.90, orderable |
| Colour | Yes (Bayer RGGB) | No |
| Shutter | Rolling, 9.45 µs per binned row *(from driver timing)* | Global |
| Light per pixel at equal exposure | ~0.2–0.4× *(est.)* | 1× |
| Ball at 2.5 m, best whole-frame mode | ~41 px (21 fps) or ~20 px (41–80 fps) | ~15 px (100 fps) |
| Fast band | ~800 fps at ~100 rows *(by driver timing; measured 841 fps at 96 rows on older code)*, needs a kernel patch | ~805 fps, working today |
| Switching speed modes | Unproven; driver mode changes restart the stream | One group-hold write, working |
| Hardware sync | None; frame-length steering or timestamps | FSIN trigger, phase lock working |
| NIR / 850 nm lighting | No (IR-cut filter, probably) | Yes |
| Integration work | Days: kernel mode, registers, row timing, colour detector, recordings, calibration | Cable and calibration |
| Best for | **Finding** a coloured object among distractors | **Following** fast; finding a dark object |

## What colour does not fix
- **A black ball.** Its pixels are near zero in all three channels, so its colour is just noise. Colour still helps indirectly: it rejects shadows (wall hue) and skin and handles laser glare by channel. But the ball itself is still found by darkness, where the IMX219 has less light.
- **A dim wall when looking for a dark object.** Only light fixes that: wall lighting, longer exposure, or 850 nm.
- **Lack of light at 1 ms.** If the colour camera must also track at 1 ms, it sees less than the OV9281. Its strength is in longer-exposure frames while finding the object.
- **Distractors of the same colour.** A ball-coloured shirt or poster defeats the colour test. Shape, size and motion stay necessary, and colour adds to them rather than replacing them.

Some of colour's benefit is available without a colour camera:
- **A bright white or retroreflective ball** would also escape the dim-wall problem on the OV9281. It would not separate the ball from lamps, the laser spot or white clothing, which colour does.
- **A coloured filter in front of the mono OV9281** gives one fixed colour channel. That is cheap and keeps the global shutter, but it costs light and gives up the ratio tests.

## How to decide
1. **Decide the object first.** Can it be a saturated, ideally fluorescent colour that is rare in the room (fluorescent green or orange are typical)? If yes, the IMX219 earns its integration work. If the object must stay a black ball, buy the second OV9281.
2. **Find out the laser's wavelength.** If it is far from the ball's colour (say a 450 nm blue laser and a green or orange ball), the glare benefit is real. Note it in [hardware-setup.md](../docs/hardware-setup.md) either way.
3. **Test the light with a phone before ordering.** In manual or RAW mode at about 1/1000 s and 1/100 s under the room lamps, photograph the candidate ball against the wall, its shadow, a hand, the laser spot and the person behind. Compare R/G and B/G of each region. If the ball does not stand clearly apart at 1/100 s, a colour camera will not do better.
4. **Both together would come to ~CHF 63 with shipping.** That is over the CHF 50 limit, but it keeps the proven pair available while the IMX219 is integrated. The OV9281 also remains the fallback if the IMX219's band mode cannot be made to work.

## Unverified
- How much light the IMX219 actually gets against the OV9281: no measured quantum-efficiency comparison was found; 0.2–0.4× is an estimate.
- Whether the Waveshare 26184 board has an IR-cut filter, which connector it has, and which cable comes with it.
- IMX219 band mode, the 0x0104 hold register and 0x0150 frame-bank switching under unicam on Pi 3B/4B.
- The full-field RAW8 binned frame rate (~80 fps) is an estimate from driver timing.
- The laser wavelength and how much its glow leaks into the other Bayer channels.
- The ~40 mm ball size, inferred from pixel sizes in [detection-dev.md](../docs/detection-dev.md).
- How well shadows keep their hue under this room's mix of lights.
