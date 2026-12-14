# Integration effort/risk and detection benefit of a new (colour) camera for the Pi stereo tracker

Scope: how each candidate (OV9782, RPi GS camera / IMX296, IMX219, OV5647, IMX708, IMX462/IMX290) fits the existing custom V4L2 + direct-I2C pipeline on Pi 3B / Pi 4B, and how much colour actually helps detection. Researched 2026-12-08. Prices/shop availability are out of scope here.

## 1. Driver / OS support on Pi 3B and Pi 4B (unicam V4L2 path)

### Takeaway
Every candidate except the OV9782 has an in-tree Raspberry Pi kernel driver and a `dtoverlay` that runs over unicam on the standard 15-pin/2-lane connector (imx219, imx290/imx327/imx462, imx296, imx708, ov5647, ov9281). OV9782 has **no upstream or Raspberry Pi kernel driver and no overlay** as of mid-2026: a libcamera patch series for it was deferred in June 2026 because the kernel driver had not been submitted. Of the candidates, it carries the most integration risk on paper. In practice the risk is smaller for this project, because the custom code only needs unicam to deliver raw bytes and does its own register writes.

### Cited Findings
- Raspberry Pi overlay README (rpi-6.12.y) lists, for "Unicam 1, the standard camera connector on most Pi variants":
  - `imx219`: params rotation, orientation, media-controller, cam0, vcm, and `4lane` ("requires a Compute Module (1, 3, 4, or 5) or Pi 5").
  - `imx290`: params `4lane`, `clock-frequency` (37.125 MHz for Vision Components, the default; 74.25 MHz for Innomaker) and `mono`. `imx327` and `imx462` are separate overlays with the same params, but `4lane` for imx462 is CM1/3/4 only.
  - `imx296`: params `clock-frequency` (54/37.125/74.25 MHz), `always-on` ("keeps the regulator powered so I/O lines such as XTRIG are not pulled to 0V") and `sync-sink`.
  - `imx708`: `link-frequency` 450000000 (default) / 447000000 / 453000000, plus `vcm`.
  - `ov5647`: standard params plus `vcm`.
  - `ov9281`: params `arducam` (slows the regulator for Arducam modules), `clk-continuous` (raises max frame rate slightly, "Reportedly does not work on Pi 3") and `trigger-mode` (0 normal; 1 means a frame is output only on a rising edge on FSIN).
  - Source: [raspberrypi/linux overlays README](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/arch/arm/boot/dts/overlays/README)
- The README has no entry for ov9782 or ov9282 — [overlays README](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/arch/arm/boot/dts/overlays/README)
- Upstream, the OV9281 was added to the existing **ov9282** driver by Alexander Stein in 2022 ("quite similar to OV9282", based on the RPi downstream driver). Dave Stevenson also made 2022 changes so the driver works with libcamera. No upstream patch adding OV9782 was found — [lore: OV9281 support v4](https://lore.kernel.org/all/8015285b-940b-503a-159e-66f10a34a999@linaro.org/T/); [patchwork: Dave Stevenson ov9282 updates](https://patchwork.kernel.org/project/linux-media/cover/20221028160902.2696973-1-dave.stevenson@raspberrypi.com)
- libcamera "[PATCH v4 0/4] Add OV9782 sensor support" by Mathias Petersen, around 4 May 2026:
  - It registers OV9782 with the Raspberry Pi **OV9281 camera helper** (a 1-line change) and adds VC4 and PiSP tuning files.
  - Dave Stevenson asked whether OV9782 is "just a colour OV9282" that could share a driver with a new compatible string. No answer is recorded.
  - Laurent Pinchart marked the series **Deferred** on 11 June 2026 until the kernel driver is "reasonably on its way to upstream". The author had not submitted it.
  - Dave Stevenson said dtoverlays live in the downstream RPi kernel tree and offered to review one once the driver is upstream.
  - Source: [libcamera patchwork cover 26631 comments](https://patchwork.libcamera.org/api/covers/26631/comments/)
- Arducam sells OV9782 modules mostly for Luxonis DepthAI/OAK (20-/22-pin FFC). One listing is marked "[Discontinued]". An Arducam forum question about whether OV9281 quad-kit docs apply to the OV9782 version went unanswered — [Arducam OV9782 for OAK](https://www.arducam.com/product/ov9782-color-global-shutter-wide-angle-oak/); [Arducam discontinued listing](https://www.arducam.com/blog/?p=89146); [Arducam forum](https://forum.arducam.com/t/camarray-arducam-1mp-ov9782-color-quad-camera-bundle-kit-with-rpi4b/3182)
- Camera compatibility:
  - The Raspberry Pi camera docs say the official modules are "compatible with all Raspberry Pi computers with Camera Serial Interface (CSI) connectors". The 15-pin connector is used on flagship models before Pi 5 — [RPi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
  - Same page: the **Camera Module 2 sensor changes from IMX219 to IMX355 for units made from November 2026** (both 8 MP). A new official "Camera Module 2" may therefore not be an IMX219 — [RPi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
- IMX708 (Camera Module 3) on Pi 0–3:
  - Arducam says it works on Pi 0–3 under Bookworm/Bullseye only after selecting GL (Full KMS) — [Arducam IMX708 docs](https://docs.arducam.com:443/Raspberry-Pi-Camera/Native-camera/12MP-IMX708/)
  - A DietPi user got it working with `camera_auto_detect=0`, `dtoverlay=imx708` and `vc4-kms-v3d`. Another thread reported "no cameras available" — [DietPi forum](https://dietpi.com/forum/t/pi-camera-module-3-libcamera-cant-detect-camera/17009/9)
  - Waveshare lists IMX708 as supported on "All Raspberry Pi boards" — [Waveshare wiki](https://www.waveshare.com/wiki/Raspberry_Pi_Camera_Module_3)
- imx296 driver:
  - Compatibles: `sony,imx296` (auto-detects mono LL vs colour LQ from a sensor register), `sony,imx296ll` and `sony,imx296lq`.
  - Colour variants output 10-bit Bayer (SRGGB10 etc., order depends on flips); mono outputs Y10.
  - Nominal MIPI rate is 1188 Mbps (internal range 1122–1198 Mbps); pixel rate is reported as 118.8 Mpix/s.
  - Source: [raspberrypi/linux imx296.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx296.c)
- A July 2025 Ubuntu raspi kernel SRU fixed "Arducam ov9281 crashes on Raspberry Pi 4/5" by pulling in missing upstream patches. Older or distro kernels may lack such fixes — [Ubuntu kernel-team list](https://lists.snapcraft.io/archives/kernel-team/2025-July/161767.html)

### Inferences
- The custom code bypasses libcamera's pipeline. So the kernel driver only has to power the sensor, give unicam a matching CSI-2 configuration (lanes, data type, link frequency) and start/stop streaming; the code writes its own registers. For **OV9782** this suggests a cheap route: run the existing `ov9281` overlay/driver if the chip ID check passes (or with the check patched out). The 10-bit Bayer data would then arrive labelled Y10/mono, which does not matter to code that reads raw buffers. **This is unverified**: whether OV9782 reports the same chip ID as OV9281 is unknown (see Gaps).
- **IMX296 (RPi GS camera)** is the lowest-risk colour global-shutter choice for the driver: it is in-tree, auto-detects colour vs mono, and is officially supported on all CSI-connector Pis including 3B.
- **IMX708** is the riskiest of the official cameras on a Pi 3B: it has config quirks and is a large 12 MP rolling-shutter sensor with PDAF/HDR modes. It brings nothing a tracker needs.
- **IMX219:** new official RPi "Camera Module 2" units may now carry IMX355, which has no driver mentioned in the overlay README fetched. Buy an explicitly IMX219-labelled clone, or check which sensor the unit has.

### Gaps
- No source confirms the OV9782 chip-ID value, or whether its register map matches OV9281's. The OV9782 datasheet is not public (only OmniVision's product brief), and no source states that "OV9782 = colour OV9282".
- Whether IMX296 streams reliably on a **Pi 3B** at 1188 Mbps on its single lane was not explicitly confirmed by a Pi 3-specific report. Only the generic "all CSI Pis" statement was found.
- An IMX355 overlay/driver for the newer Camera Module 2 was not checked.

## 2. Register-level control while streaming (windowing, VTS/exposure/gain, group hold, datasheets)

### Takeaway
IMX296 gives the most usable, openly coded control path. Its driver exposes:
- arbitrary crops (multiples of 4, minimum 96×88) through FID0 ROI registers;
- VMAX/SHS1/gain registers;
- a REGHOLD bit (0x3008) that is defined but unused by the driver, so the custom code can use it for atomic updates.

OV9782 would most likely keep the OV9281 register idioms (0x3800 window, VTS, group hold), but this is unconfirmed and there is no public datasheet. IMX219 and OV5647 register sets are officially under NDA, though IMX219 high-fps cropping is well documented by hobbyists (about 1000 fps at 640×75).

### Cited Findings
- **IMX296 crop and timing:**
  - Crop is set through the V4L2 selection API. Edges and sizes must be multiples of 4, from 96×88 to 1456×1088. The driver programs FID0 ROI registers when the crop is not full-frame.
  - VMAX (24-bit) = height + vertical blanking (minimum 30 lines). HMAX is fixed at 1100.
  - Exposure is written to SHS1 = VMAX − exposure. Analogue gain is register 0x3204, range 0–480.
  - Binning bits exist, but binned sizes are not exposed because "binning does not seem to work on either variant".
  - REGHOLD at 0x3008 is defined but unused.
  - Source: [imx296.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx296.c)
- **RPi GS camera:** 1456×1088, 60 fps full frame, 6.3 mm diagonal, minimum exposure 30 µs "given enough light" — [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html); pixel size 3.45 µm — [RPi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
- **OV9782:**
  - OmniVision brief: 1/4", 1280×800, 3 µm OmniPixel3-GS pixel, 1280×800 @ 120 fps and VGA @ 180 fps, 2-lane MIPI or DVP, CRA 26.78°, frame synchronisation, strobe control, defect pixel correction — [OV9782 product brief](https://www.ovt.com/wp-content/uploads/2022/01/OV9782-PB-v1.0-WEB.pdf); [OVT OV9782 page](https://www.ovt.com/sensors/OV9782)
  - Luxonis: 1280×800 at 129 fps on RVC2 with 2 lanes; 1280×720 crop at 143 fps; minimum manual exposure 10 µs. No QE figure is given — [Luxonis OV9782](https://docs.luxonis.com/hardware/sensors/OV9782)
- **IMX219:**
  - The raspiraw README notes that the OV5647 and IMX219 register sets are under NDA — [6by9/raspiraw](https://github.com/6by9/raspiraw)
  - Hermann Stamm-Wilbrandt measured about 1007 fps at 640×75, with an empirical rate formula of fps ≈ 76034/height + 67 (predicted 859 vs measured 841 fps at height 96). 640 px is probably the minimum read width.
  - The Pi module wires only 2 of the sensor's 4 lanes, which caps the frame rate.
  - Sources: [Hackaday: 1000 fps Pi camera](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera); [Notebookcheck](https://www.notebookcheck.net/Raspberry-Pi-Camera-A-high-speed-camera-at-a-bargain-price.457413.0.html); [Robert Elder 660 fps](https://blog.robertelder.org/recording-660-fps-on-raspberry-pi-camera/)

### Inferences
- **IMX296 cropped frame rate (estimate, not measured):** 60 fps at 1088 + 30 rows gives roughly 1/(60 × 1118) ≈ 14.9 µs per line. A 96-row band (≈ 126 lines with blanking) could then reach about 500 fps, and the 88-row minimum slightly more. That is fast but below the OV9281's ~805 fps. Verify on hardware.
- IMX296 has a working REGHOLD bit and public driver source, so the custom code's "group hold + window + VMAX + SHS + gain" pattern ports directly. The register addresses are different, which means new code.
- **IMX219** can match the OV9281 band frame rates (about 800–1000 fps for 75–96 rows). But it is rolling shutter, and the NDA register map means relying on hobbyist-documented registers.

### Gaps
- No public OV9782 datasheet, and no confirmation that group-hold/window/VTS addresses match OV9281's.
- No sourced maximum fps for a cropped IMX296 window. The estimate above is my own.
- Per-frame register latency (how many frames until exposure/gain changes take effect) was not found for IMX296 or OV9782.

## 3. Hardware sync (FSIN / XVS / XTRIG) and aligning two different sensor models

### Takeaway
Two candidates have usable external trigger paths on the Pi:
- **OV9281 / OV9782:** FSIN. The Pi `ov9281` overlay has a `trigger-mode` that outputs a frame on each FSIN rising edge, and OVT lists frame sync for OV9782.
- **IMX296 (RPi GS camera):** XTRIG, documented in detail by Raspberry Pi. XTR is a **1.8 V input**, R11 must be removed if Q2 is fitted, and exposure equals the low-pulse width + 14.26 µs.

Two different sensor models can therefore both be driven from the same 10 Hz-derived trigger or GPIO pulse train. The GS camera cannot be XVS-synchronised with an HQ camera, and nothing documents cross-model XVS sync.

### Cited Findings
- **RPi GS camera external trigger:**
  - Pulse "XTR". If Q2 is fitted, remove R11, otherwise trigger mode does not work.
  - "XTR is a 1.8 V input": use a level shifter or divider. The Pico example uses 1.5 kΩ in series from the GPIO and 1.8 kΩ from XTR to GND.
  - "The exposure time is equal to the low pulse-width time plus an additional 14.26 μs."
  - "Frame rate is directly controlled by how often you pulse the pin."
  - Enable with `echo 1 | sudo tee /sys/module/imx296/parameters/trigger_mode`, plus `camera_auto_detect=0` and `dtoverlay=imx296,always-on`. Fix the shutter and gain, or frames are dropped while AGC/AWB settle.
  - Source: [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- **RPi XVS sync:** join XVS, GND and XHS between cameras; bridge the MAS pad on the sink. Raspberry Pi recommends external trigger instead for GS cameras, and "You can't synchronise a GS Camera with an HQ Camera" — [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- **imx296 driver:** the `trigger_mode` parameter (overridden by a DT `trigger-mode` property) sets trigger enable plus "fast low-lag trigger". Sync-select registers are defined but unused — [imx296.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx296.c)
- **ov9281 overlay:** `trigger-mode=1` means "a frame is output only on a rising edge on the FSIN pin" — [overlays README](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/arch/arm/boot/dts/overlays/README)
- **OV9782** lists frame synchronisation and strobe — [OVT OV9782 page](https://www.ovt.com/sensors/OV9782)
- **imx219, imx708, ov5647:** the Pi overlays have no sync or trigger params. imx290/imx462 have none in their overlays either. The camera-mux overlays have per-port `sync-source`/`sync-sink` params, but sync-source is otherwise listed only for imx378/imx477 — [overlays README](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/arch/arm/boot/dts/overlays/README)

### Inferences
- With XTRIG, the GS camera's exposure is set by the pulse width, not a register. A Pi 4B GPIO (PWM, or pigpio-style timed pulses) phase-locked to the 10 Hz reference could drive both the OV9281 FSIN and the IMX296 XTR at a common or integer-ratio rate. The XTR line needs the 1.8 V divider, and the R11 removal is a small SMD job.
- Since the EKF already fuses each ray at its own timestamp, hard sync is a nicety, not a requirement. What matters is an accurate per-frame timestamp; trigger-time or SOF timestamps from unicam suffice.
- IMX219, OV5647 and IMX708 have no hardware trigger on Pi modules. They can only be soft-aligned (the VTS phase-lock trick the project already uses), and they are rolling shutter.

### Gaps
- No source found on the maximum trigger rate or minimum inter-pulse gap for IMX296 in XTRIG mode with a cropped window.
- No found documentation of FSIN behaviour or electrical level on OV9782 modules. On OV9281 Arducam boards FSIN is typically exposed on a pad; for OV9782 Pi-format boards this is unknown.

## 4. How much colour helps detection, and what it costs

### Takeaway
Colour helps most when the ball has a saturated hue that the wall and clutter do not share. Chromaticity (ratios such as r/g, b/g or hue) cancels multiplicative brightness changes, so 100 Hz flicker largely drops out, and a per-pixel colour-distance test is cheap. The literature also shows that colour alone is fragile:
- fixed colour tables fail under different lighting;
- skin and similar-coloured objects cause false positives;
- dark or small balls give weak responses.

Successful high-speed systems combine colour with motion (background subtraction) and shape. Costs:
- roughly 1/3 of the light per pixel through the CFA (a general physics estimate; no source found);
- half the per-channel resolution;
- the cost of demosaicing (debayering 4×VGA@200 Hz took ~50% of a 3.4 GHz core per stream in RTblob).

Working on raw 2×2 Bayer quads as half-resolution colour pixels avoids demosaicing entirely.

### Cited Findings
- **RTblob** (TU Darmstadt / MPI, table-tennis robot):
  - Detects uniformly coloured balls "based on their color and shape at a speed of over 800 frames per second" and tracks a ball from 4 cameras at 200 Hz.
  - It calls coloured-ball detection "particularly simple and robust" because uniform colour "allows the use of efficient color filtering".
  - Per-pixel interest = 1 − mean over channels of |gain·channel − ref|^(1/γ), with camera gains (1, 1.15, 1.3) and γ = 0.5. The reference colour sometimes has to be adjusted to avoid high responses on background objects.
  - Debayering of 640×480 Prosilica GE640C colour streams "causes a CPU load of approximately 50%" per 3.4 GHz core, and conversion to colour triples the data.
  - False positives arise when the ball is "small and dark in the background". The stated limitation is dependence on "global illumination".
  - Accuracy was below 20 mm per axis at more than 5 m.
  - Source: [RTblob paper, Lampert & Peters, JRTIP 2010](https://www.ias.informatik.tu-darmstadt.de/uploads/Publications/rtblob-jrtip2010_6651[0].pdf)
- **Table-tennis stereo at 150 Hz:** "multi-threshold segmentation" combining HSV thresholds, motion detection and shape features. "The segmentation only based on color feather may lead to wrong detection" (hands and face mistaken for the orange ball). YCbCr separated an orange ball from skin better than HSV — [Ping-pong robotics with high-speed vision](https://typeset.io/pdf/ping-pong-robotics-with-high-speed-vision-system-khspdrdxov.pdf); [PMC6316619](https://pmc.ncbi.nlm.nih.gov/articles/PMC6316619)
- **Event-camera table-tennis work (2026)** moves away from colour, arguing that colour segmentation is tied to a specific visual signature, whereas events "encode motion rather than appearance" — [1000 Rallies, arXiv 2606.25620](https://arxiv.org/pdf/2606.25620)
- **RoboCup Aibo work:** a colour cube trained under bright light was "totally lost" under dark illumination, and vice versa. The fix was to classify the lighting and switch colour tables — [UT Austin Villa LNAI 2004](https://www.cs.utexas.edu/%7EAustinVilla/papers/LNAI2004-vision.pdf)
- **Colour-space robustness:** YCbCr segmentation was sensitive to small illumination changes, so LAB was adopted for "some robustness/invariance". HSI is "quite insensitive against changes in intensity" but only works on saturated colours — [Edinburgh IROS05](https://homepages.inf.ed.ac.uk/msridhar/Papers/iros05_basevision.pdf); [Springer RoboCup SSL chapter](https://link.springer.com/content/pdf/10.1007/3-540-45324-5_22.pdf)
- **Colour-similarity detector on NAO:** detection rate comparable to colour tables under static light and "substantially better under changing illumination". Lookup-table pixel classification takes about 0.12 ms per image — [Härtl et al., RoboCup 2014](https://www.informatik.uni-bremen.de/kogrob/papers/RC-Haertl-etal-14.pdf)
- **Raw-domain processing:** treating each RGGB 2×2 block as one pixel is a "half-size" conversion without interpolation — [Unique Photo Q&A](https://www.uniquephoto.com/community/qa/can-a-bayer-raw-file-be-converted-to-a-lower-resolution-rgb-image-without-demosaicing); colour processing before demosaicing on 2×2 superpixels — [USPTO 7668366](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7668366). RawSeg segments raw Bayer directly, noting raw keeps colour information "with a single channel", cutting storage and compute — [par.nsf.gov RawSeg](https://par.nsf.gov/biblio/10542666/media/xml)

### Inferences (project-specific)
- **Flicker:** 100 Hz flicker is mostly a common multiplicative scale on R, G and B. Chromaticity (e.g. R/G, B/G per Bayer quad) is therefore nearly flicker-invariant, which could replace or simplify detector v3's flicker scaling. Caveat: some lamps (fluorescent phosphor persistence, some LEDs) also shift colour slightly over the cycle; no source quantified this.
- **Dark-frame problem:** at 1 ms exposure and gain 154, 77% of the wall is less than 10 levels above black. Colour ratios on such dark pixels are dominated by noise, so chromaticity is only meaningful where the ball itself is reasonably bright. Combine a brightness or background-difference gate with a colour test (RTblob, the 150 Hz table-tennis system and the NAO detector all mix colour with other cues).
- **Light budget:** the CFA passes roughly 1/3 of the light per pixel (my estimate; no sourced QE comparison found). OV9782 (3 µm) and IMX296 (3.45 µm) would need roughly 3× the gain or exposure of the mono OV9281 for equal SNR, which makes the short-exposure dark-wall problem worse. A brightly coloured (e.g. fluorescent orange or green) ball partly offsets this.
- **Resolution:** a ball at 1.4–2.4 m covers tens of pixels on a 1 MP sensor. Halving the resolution with 2×2 quads keeps it well above the detection floor. Sub-pixel centroiding precision drops roughly by the quad size, so triangulation noise on that camera rises.
- **CPU:** a 2×2 quad pass costs about one read of the raw buffer: for each quad, compute sum = R+G1+G2+B and ratios via a LUT. That fits a Pi 3B/4B at band sizes. Full demosaicing is unnecessary.
- **Mono-only alternative:** with a mono sensor, a coloured optical filter on the lens (e.g. one matching the ball colour) gives some of the same discrimination at full resolution without a CFA, but it loses the flicker-invariant ratio. This is my suggestion, not sourced.

### Gaps
- No quantitative study found comparing mono background subtraction with colour segmentation for ball detection under flicker.
- No published QE curves found for OV9782 vs OV9281, or for IMX296LQ vs LL, to quantify the sensitivity loss.
- No paper found specifically on 2×2-quad colour ball tracking at high fps; the method is standard practice but sourced only indirectly.

## 5. Mixed stereo pair (mono GS + colour, possibly rolling shutter, different resolution/FOV)

### Takeaway
Different resolutions, pixel sizes and FOVs are not a problem for calibrated triangulation: each camera has its own intrinsics and the EKF fuses rays. Rolling shutter is the real issue. With a rolling-shutter colour camera (IMX219/OV5647/IMX708/IMX462), each row has its own capture time. That must be modelled (row timestamp = frame-start + row × line-time), or the 2 m/s ball produces systematic triangulation errors. A global-shutter colour sensor (OV9782, IMX296) avoids this.

### Cited Findings
- Rolling-shutter stereo pairs capture rows "at separate poses for different timepoints", warping moving objects. Per-row capture time can be computed from frame start time and readout speed — [USPTO 11451760](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11451760)
- Saurer et al. (ICCV 2013) derive rolling-shutter stereo algorithms for fast camera motion — [Saurer RS stereo ICCV 2013](https://openaccess.thecvf.com/content_iccv_2013/papers/Saurer_Rolling_Shutter_Stereo_2013_ICCV_paper.pdf)
- Albl et al. (CVPR 2020): prior rolling-shutter stereo triangulation is iterative and needs a non-negligible baseline — [Albl CVPR 2020](https://openaccess.thecvf.com/content_CVPR_2020/papers/Albl_From_Two_Rolling_Shutters_to_One_Global_Shutter_CVPR_2020_paper.pdf)
- Wang et al. model pose as a function of image row using a readout-time ratio — [arXiv 2006.07807](https://arxiv.org/pdf/2006.07807.pdf)
- A stereo patent notes that for fast objects, vertical motion of only 25 px/frame can cause a 1 px parallax error with rolling shutters — [EP2946336B1 / related patent](https://patents.google.com/patent/EP2946336B1/en)

### Inferences
- The EKF already handles per-camera timestamps, so rolling shutter reduces to one change: give each detection the timestamp of the row containing the ball centroid. Within a narrow band (75–96 rows on IMX219) the skew within the ball is small, a fraction of the band readout time, about 1 ms. Ball shape skew is negligible at 2 m/s over roughly 1 ms (about 2 mm).
- Calibrate each camera's intrinsics separately at the resolution or crop actually used. A Bayer camera processed as 2×2 quads has half-resolution intrinsics (fx/2, cx/2 with a quarter-pixel offset convention). Keep this consistent between calibration and runtime.
- Different FOVs change the overlap volume. Choose the colour camera's lens so its FOV covers the same 1.4–2.4 m working volume as the OV9281.

### Gaps
- No source found specifically on calibrating mono/colour mixed stereo pairs. Standard OpenCV stereo calibration handles different intrinsics, but this was not separately sourced.

## 6. Alternatives without colour: IR filter + IR LED / retroreflective ball

### Takeaway
An IR approach can make the ball the brightest thing in the frame with the existing mono OV9281 and no new sensor, and it suppresses lamp flicker. It uses 850 nm LEDs next to the lens, an 850 nm band-pass filter on the lens, and a retroreflective or IR-bright ball. This is the standard motion-capture technique.

### Cited Findings
- OptiTrack says third-party IR LEDs should emit near 850 nm, otherwise the camera's band-pass filter attenuates the light. It suggests a 700 nm short-pass + 800 nm long-pass pair as an alternative — [OptiTrack markers v3.0](https://docs.optitrack.com/v3.0/motive/markers); [v3.4](https://docs.optitrack.com/v3.4/motive/markers)
- Retroreflective markers need intact surfaces to reach brightness thresholds; worn ones track less reliably — [OptiTrack markers v2.3](https://docs.optitrack.com/v2.3/motive/markers)
- A narrow band-pass centred on the LED wavelength increases retroreflector contrast. Short exposures and band-pass filters sharpen marker contrast when the light source is close to the camera — [USPTO 7387393](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7387393); [USPTO 12682480](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12682480)
- A 2026 setup replaced an IR-cut filter with an 850 nm band-pass (useful 820–910 nm) and an 850 nm 1 W LED — [arXiv 2604.12949](https://arxiv.org/pdf/2604.12949)
- RTblob notes that commercial high-performance trackers use "active illumination by pulsed LEDs and IR reflective markers" (VICON) — [RTblob paper](https://www.ias.informatik.tu-darmstadt.de/uploads/Publications/rtblob-jrtip2010_6651[0].pdf)
- The OV9782 brief and page list strobe control. The OV9281 family has a strobe output usable to pulse LEDs during exposure — [OVT OV9782 page](https://www.ovt.com/sensors/OV9782)

### Inferences
- The OV9281 is a mono sensor, so it has good NIR response. Pulsing an 850 nm LED ring only during the 1 ms exposure (via strobe or the same trigger) concentrates power and leaves incandescent and fluorescent flicker mostly out of band.
- Caveats: the laser galvo spot may be visible if the laser is in the NIR or the filter passes it. Retroreflective tape on a ball needs the LEDs coaxial with each camera. A plain white or IR-bright painted ball also works, with less contrast.

### Gaps
- No ball-specific DIY IR tracking reference was found; the sources are mocap vendor docs and patents.
- Stocked 850 nm band-pass filters for M12 lenses and their prices were not researched here.
