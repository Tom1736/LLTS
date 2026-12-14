# Color rolling-shutter MIPI CSI-2 cameras for the Pi as the second tracker camera

Scope: cheap (<50 CHF) color rolling-shutter CSI-2 modules usable on a Pi 3B / Pi 4B (15-pin, 2-lane CSI). For each: how fast it can go, its line time (which sets rolling-shutter skew), whether its ROI/VTS can be changed per frame over I2C, color/NIR, and price. The project context: a ball at ~2 m/s, 1.4–2.4 m away, 100 Hz lamp flicker. The current OV9281 code moves a row band each frame under group hold and phase-locks VTS to a 10 Hz pulse.

Unless a value is quoted directly, numbers marked "derived" are my arithmetic from constants in the Raspberry Pi kernel drivers: line time = line_length / pixel_rate, and fps = pixel_rate / (line_length x (height + vblank_min)).

## Q1. Candidates: official modes, fastest documented rates, and line time

### Takeaway
The IMX219 (Pi Camera v2 and its clones) is the best documented cheap color sensor for high frame rates. Its official 640x480 mode runs at 206 fps with a 9.45 µs line time (analog 2x2 binning). Hermann Stamm-Wilbrandt's raspiraw work reached 640x75 at about 1007 fps on a stock Pi. A ~100-row binned band at roughly 800 fps is plausible by the same timing arithmetic. The IMX708 (Camera Module 3) has a similar line time (9.2 µs at 1536x864p120), but its register map is not public. The OV5647 (v1) reached 660–750 fps at 640x64 but has slower lines. The IMX290/327/462 "starlight" family is limited to 60 fps in the mainline driver on 2 lanes. The IMX477 (HQ) runs 1332x990 at 120 fps but costs more than the budget once a lens is added.

### Cited Findings
**Official Raspberry Pi mode tables**
- Official video modes from the Raspberry Pi docs:
  - Camera Module 2 (IMX219, 3280x2464, 1.12 µm pixels): 1080p47, 1640x1232p41, 640x480p206.
  - Camera Module 3 (IMX708, 4608x2592, 1.4 µm): 2304x1296p56, 2304x1296p30 HDR, 1536x864p120.
  - HQ Camera (IMX477, 4056x3040, 1.55 µm): 2028x1080p50, 2028x1520p40, 1332x990p120.
  - GS Camera (IMX296, 1.6 MP, 3.45 µm, global shutter): 1456x1088p60.
  — [Raspberry Pi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
- **New in late 2026:** the Raspberry Pi docs say that "Camera Module 2 units made from November 2026 use the Sony IMX355 sensor instead" of the IMX219, both 8 MP. A newly bought official v2 board may therefore not be an IMX219. IMX219 clones are unaffected. — [Raspberry Pi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)

**IMX219: Raspberry Pi kernel driver (`drivers/media/i2c/imx219.c`, rpi-6.12.y)**
- Timing constants:
  - Pixel rate is 182.4 MHz on 2 lanes (281.6 MHz on 4 lanes), with a 456 MHz link frequency.
  - The line length is fixed: `IMX219_PPL_DEFAULT = 3448`, written to 0x0162, for all modes.
  - `IMX219_VBLANK_MIN = 32`; the frame-length register (VTS) is 0x0160.
  - Exposure 0x015A, analog gain 0x0157, digital gain 0x0158.
  - Binning registers 0x0174/0x0175, with values NONE=0, X2=1, X2_ANALOG=3.
  - In X2_ANALOG modes the driver doubles the pixel rate (`imx219_get_rate_factor()` returns 2).
  — [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c)
- Driver modes: 3280x2464 (VTS 3526), 1920x1080 cropped (1763), 1640x1232 binned (1763), 640x480 binned (1763). The 640x480 mode uses analog binning for both 8- and 10-bit output. The 1640x1232 mode uses analog binning only for 8-bit and digital binning for 10-bit. — [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c)
- The analog-binning pixel-rate scaling was added upstream in 2025 (Jai Luthra, "Scale the pixel rate for analog binning"). Its stated reason: when "the analog binning mode is used for high framerate operation, the pixel rate is effectively doubled". — [patch on LKML](https://lkml.iu.edu/hypermail/linux/kernel/2502.0/02737.html)
- **Derived IMX219 line times**, which reproduce the official fps exactly:
  - Unbinned: 3448 / 182.4 MHz = **18.9 µs/line**, so 1080p = 182.4e6 / (3448 x 1112) = 47.6 fps (official 1080p47).
  - Analog 2x2 binned: 3448 / 364.8 MHz = **9.45 µs per output line**, so 640x480 = 364.8e6 / (3448 x 512) = 206.6 fps (official p206).
  - Digitally binned 10-bit 1640x1232: 182.4e6 / (3448 x 1264) = 41.9 fps (official p41).
  — derived from [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c) and [RPi docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
- The driver's 640x480 mode crops the center 1280x960 sensor region (crop = width x binning, centered). That is roughly 39% of the full sensor width, so the field of view is narrower than the full-FOV modes. — [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c)

**IMX219: raspiraw high-fps results (Hermann Stamm-Wilbrandt)**
- fork-raspiraw claims "up to 750/1007 fps for v1/v2 camera". Its table for Pi 2B/3B includes 640x128 at 350 fps (665 fps for the `_s` variant), 640x64 at 665/750, 640x32 at 750, and 1296x720_S at 190. "Where is the limit?" shows 640x64 stretched at 900 fps. — [fork-raspiraw](https://github.com/Hermann-SW/fork-raspiraw)
- Notes from the Hackaday comments:
  - Hermann gives the empirical v2 (IMX219) formula fps = 76034/height + 67. It gives 640x240 at 383 fps, predicts 859 fps for height 96 (841 fps measured), and he got 640x75 at 1007 fps "on the stock Pi".
  - The "640x150_s" mode captures every other line (75 lines) out of 150.
  - He calls 1007 fps the maximum he reached and says it needs ~57 MB/s.
  - On rolling shutter, he says the v2 always shows an "extreme rolling shutter effect" even at 75 rows. To freeze a fast mousetrap bar he needed a 12 µs shutter and ~5000 lm of light.
  — [Hackaday 2020](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera)
- An FPGA/4-lane IMX219 project (circuitvalley) lists these tested modes: 1280x720@120, 640x480@200, 640x128@682, 640x80@1000. The Pi itself only routes 2 lanes. — [Hackaday 2020](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera)
- An unmerged 2021 IMX219 driver rewrite defined these modes: 1280x720 cropped "120 FPS" (VTS 850), 640x480 binned "200 FPS" and 640x80 binned "1000 FPS" (both VTS 481, binning mode 3 = analog). It claims "up to 1000FPS" on 4 lanes and says on 2 lanes "the maximum achievable frame rate gets lower" because of bandwidth. — [LKML 2021 review thread](https://lkml.iu.edu/hypermail/linux/kernel/2101.2/00490.html)
- raspiraw requires the legacy camera stack, which conflicts with libcamera/picamera2. — [Hermann-SW gist (search summary)](https://gist.github.com/Hermann-SW/336063988f502047b6ebddd09b2038f5)

**OV5647 (Camera v1 and clones)**
- Raspberry Pi kernel driver `ov5647.c`:
  - Modes: 2592x1944 (hts 2844, 87.5 MHz), 1080p30 (hts 2416), 2x2 binned 1296x972 (hts 1896), and VGA 640x480 "60fps" (55 MHz pixel rate, hts 1852, vts 504).
  - `OV5647_VBLANK_MIN = 24`.
  - HTS and VTS are written to 0x380C and 0x380E through the HBLANK and VBLANK controls.
  — [ov5647.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/ov5647.c)
- **Derived OV5647 line times:** full resolution 32.5 µs, 1080p 27.6 µs, binned 1296x972 21.7 µs, driver VGA mode 33.7 µs (which gives 55e6 / (1852 x 504) = 58.9 fps). — derived from [ov5647.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/ov5647.c)
- High-fps results:
  - Robert Elder recorded 640x64 at 660 fps on a v1 camera with a Pi 3B (`-md 7 --vinc 1F --fps 660`) and says the "$6 camera" is limited to 640x64. RAM-disk recording lasts 20–40 s, and exposure and lighting "are critical". — [Robert Elder blog](https://blog.robertelder.org/recording-660-fps-on-raspberry-pi-camera/)
  - fork-raspiraw exposes OV5647 registers directly: `-r "380A,0040;3802,78;..."`, plus `-hi`/`-vi` shortcuts for skip registers 0x3814/0x3815. — [fork-raspiraw](https://github.com/Hermann-SW/fork-raspiraw)
  - Hermann also built an external global-shutter trick for the v1 camera. — [Raspberry_v1_camera_global_external_shutter](https://github.com/Hermann-SW/Raspberry_v1_camera_global_external_shutter)

**IMX708 (Camera Module 3)**
- Raspberry Pi kernel driver `imx708.c`:
  - Full res 4608x2592: 595.2 MHz, line_length 15648.
  - 2x2 binned 2304x1296: 585.6 MHz, line_length 7824, vblank_min 40.
  - 2x2 binned and cropped 1536x864: 566.4 MHz, line_length 5216, vblank_min 40.
  - HDR 2304x1296: 777.6 MHz, line_length 5216.
  - No group hold (0x0104) is written.
  — [imx708.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx708.c)
- **Derived IMX708 line times:** full 26.3 µs; 2304x1296 binned 13.4 µs (about 56 fps); 1536x864 binned **9.21 µs** (566.4e6 / (5216 x 904) = 120 fps). The 1536x864 mode crops the sensor to 3072x1728, about 2/3 of the full width. — derived from [imx708.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx708.c)

**IMX477 / IMX378 (HQ camera)**
- Raspberry Pi kernel driver `imx477.c`:
  - Pixel rate is fixed at 840 MHz.
  - Modes: 4056x3040 at 10 fps, 2028x1520 at 40 fps, 2028x1080 at 50 fps, and 1332x990 "120fps. 2x2 binned and cropped". The register comments for the last mode say "4x4 binned", so the source is self-inconsistent.
  - `IMX477_VBLANK_MIN = 48`; no group hold is written.
  - The IMX378 is supported by the same driver (chip ID 0x0378).
  — [imx477.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx477.c)
- **Derived IMX477 line time:** the minimum line length is computed as width x bpp x 840 MHz / (link_freq x 4) + 500. For the 10-bit 1332-wide mode at a 450 MHz link that gives about 6716 clocks, or about **8.0 µs/line**, and 840e6 / (6716 x 1038) = 120.5 fps, matching the official 120. The 450 MHz link frequency is my assumption because it comes from the device tree. — derived from [imx477.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx477.c)

**IMX290 / IMX327 / IMX462 ("starlight")**
- Mainline driver `imx290.c` (also in the Pi kernel):
  - Compatibles: imx290lqr (color), imx290llr (mono), imx327lqr, imx462lqr (color), imx462llr (mono).
  - Modes: 1920x1080 (HMAX min 2200, VMAX 1125) and 1280x720 (HMAX 3300, VMAX 750) at a fixed 148.5 MHz pixel rate. Both give 60 fps.
  - **No 120 fps mode** on 2 or 4 lanes.
  - No user-settable crop: the sensor window is fixed at 1948x1097.
  — [imx290.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx290.c)
- **Derived IMX290-family line times:** 1080p60 is 2200/148.5 MHz = **14.8 µs**; the 720p60 mode is 22.2 µs. 720p is only a crop, not faster. — derived from [imx290.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx290.c)
- Arducam IMX462 Pi modules list 1920x1080 at 60 fps (B0444). One product page conflicts with itself, saying 1080p is limited to 30 fps. I found no confirmation of a Pi-ready 120 fps 720p mode. — [Arducam B0444](https://www.arducam.com/product/2mp-imx462-color-ultra-low-light-starvis-camera-module-with-141h-wide-angle-m12-lens-for-raspberry-pi/); [Arducam B0423](https://www.arducam.com/product/arducam-2mp-ultra-low-light-starvis-imx462-motorized-ir-cut-camera-for-raspberry-pi/)

**IMX519 (Arducam 16 MP AF)**
- The 2023 upstream driver patch lists 4656x3496@10, 3840x2160@21, 2328x1748@30, 1920x1080@60 and 1280x720@120, and supports only 2 lanes. — [LKML IMX519 patch v6](https://lore.kernel.org/all/20230908124344.171662-1-umang.jain@ideasonboard.com/t/)
- Arducam's Pi quick-start guide lists only "1080p@30fps, 720p@60fps" for the Pi, so 120 fps may not be exposed on the Pi by default. — [Arducam IMX519 docs](https://docs.arducam.com:443/Raspberry-Pi-Camera/Native-camera/16MP-IMX519/)

### Inferences
- **IMX219 band arithmetic, analog-binned 640 wide, stock 2-lane timing:** fps ≈ 364.8e6 / (3448 x (H + 32)) ≈ 105,800 / (H + 32).
  - H = 64 gives about 1100 fps; H = 75 about 990 fps (close to Hermann's measured 1007); H = 100 about 800 fps; H = 200 about 455 fps.
  - So **a 640x~100 band at ~800 fps is consistent with known timings.** It needs a custom mode or direct register writes, because the stock driver has no arbitrary crop.
- **Full-FOV IMX219 band (1640-wide, analog binned, RAW8):** the line time is the same 9.45 µs, so fps would match the 640-wide case. RAW8 needs ~1.39 Gb/s against the 2-lane capacity of 2 x 912 Mb/s ≈ 1.82 Gb/s. RAW10 would need ~1.74 Gb/s, which is marginal. This is probably why the driver uses analog binning at 1640 only for 8-bit.
- **Line-time ranking** (lower means less skew per row): IMX477 1332 mode ~8.0 µs < IMX708 1536 mode 9.2 µs ≈ IMX219 analog-binned 9.45 µs < IMX290-family 14.8 µs < OV5647 ~15–22 µs < IMX219 unbinned 18.9 µs.
- **OV5647 fast-mode line time:** Hermann's 640x64 at 750 fps implies a frame period of 1.33 ms. If vblank is about 24 lines, that is ~15 µs/line. This is an estimate, not a documented constant.
- **Wide-FOV caveat:** the IMX708 120 fps mode and the IMX219 640x480 mode both crop the field of view. A tracker needing the full wall width would want the 1640-wide IMX219 binned readout, or a wider lens.

### Gaps
- No public IMX219 datasheet was retrieved. The minimum line_length_pck (whether 3448 is a hard floor) and the meaning of Hermann's empirical 76034/H + 67 formula versus driver timing are unverified.
- Whether IMX219 x4 binning (binning value 2) exists was not confirmed.
- The newly announced IMX355-based Camera Module 2 (from Nov 2026) was not researched: its driver, modes and line time are unknown.
- OV5640, IMX258 and IMX335 modules for the Pi were not researched: no sources were retrieved on their fps, line time or driver status on the Pi kernel.
- IMX462/IMX290 datasheet 120 fps conditions (lane count, data rate) were not retrieved.

## Q2. What rolling shutter costs for a 2 m/s ball at ~2 m, and can per-row timestamps fix it?

### Takeaway
In a small binned band the top-to-bottom skew is about 1 ms per 100 rows (9.45 µs/line on the IMX219 or IMX708). During that time the ball moves ~2 mm, comparable to the blur from a 1 ms exposure. The skew across the ball itself (tens of rows) is a fraction of a millimetre. Because row timing is deterministic (t_row = t_frame_start + row x t_line), each detection can be stamped with the time of its centroid row, which makes skew a known measurement-time offset in the EKF rather than an error. The real costs are needing much more light for short exposures with small Bayer pixels, and 100 Hz flicker producing row-wise banding.

### Cited Findings
- Line times: IMX219 analog-binned 9.45 µs per output line and 18.9 µs unbinned; IMX708 1536x864 mode 9.21 µs. — derived from [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c), [imx708.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx708.c)
- Hermann reports an "extreme rolling shutter effect" on the v2 camera even when only 75 rows are captured. His object was a mousetrap bar, far faster in angular terms than a 2 m/s ball at 2 m. He needed a 12 µs shutter and ~5000 lm to freeze it. — [Hackaday comments](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera)
- Frame rate equals 1 / (time-per-line x frame-length), so timing is fully set by line length and frame length. — [Jetson forum, IMX219 120 fps thread](https://forums.developer.nvidia.com/t/after-modifying-the-device-tree-to-enable-120-fps-on-the-imx219-camera-the-top-part-of-the-image-appears-to-be-cropped/330487)

### Inferences
- **Motion during skew:** 2 m/s = 2 mm/ms. Angularly, 2 m/s at 2 m is about 1 rad/s, or 1 mrad per ms.
  - 100-row band at 9.45 µs/row: 0.95 ms top-to-bottom, so the ball moves ~1.9 mm (~0.95 mrad) between the band's first and last row.
  - A ball covering ~30 binned rows: ~0.28 ms skew across the ball, so its image is sheared by ~0.57 mm. That is under 1 binned pixel at 2 m for a ~3 mm lens (pixel footprint ~1.5 mm at 2 m with 2.24 µm binned pixels; this optics figure is my estimate, not sourced).
  - A 1 ms exposure blurs the ball by 2 mm, so skew is no worse than the exposure blur already accepted.
- **Correcting skew with per-row timestamps:** stamp each detection at t_SOF + (row_centroid − row_0) x t_line + exposure/2. Two cameras exposing at different times are already handled by an EKF that takes asynchronous measurements, so rolling shutter only changes the per-measurement timestamp. The residual error is the ball's half-height in rows x t_line (≲ 0.15 ms, i.e. ≲ 0.3 mm of motion), which is negligible at this geometry. Vertical motion slightly stretches or compresses the ball's row extent (by ~v x skew), a sub-millimetre shape bias on the centroid.
- **Band moves each frame:** the ROI start row changes, so the row-to-time mapping must use the band's actual start row and the frame-start timestamp. The current OV9281 pipeline already tracks the band offset per frame, so this is bookkeeping.
- **100 Hz flicker:** with rolling shutter, each row samples the lamp at a different phase, producing horizontal bands. A ~1 ms band spans ~10% of the 10 ms flicker period, so within-band brightness varies only a little. Frame-to-frame brightness still swings, as it does with global shutter. Phase-locking frames to mains-related timing, or using exposures of n x 10 ms (impossible at 800 fps), is the usual remedy. Color-ratio detection (chromaticity) is more robust to flicker amplitude than raw intensity.
- **Light budget:** at 1 ms exposure, a binned 2.24 µm Bayer pixel (IMX219) collects roughly 2.24²/3² ≈ 0.56x the photon area of the 3 µm OV9281 pixel, before the ~1/3 loss from the color filter. Expect noticeably noisier images than the current mono global-shutter camera under the same lamps. This is an inference, not a measured sensitivity.

### Gaps
- No published per-row timestamp correction on Pi rolling-shutter cameras for triangulation was found. The method above is standard rolling-shutter modelling, but I did not locate a Pi-specific report.
- No measured quantum-efficiency or sensitivity comparison (IMX219 vs IMX708 vs OV9281) was retrieved.

## Q3. Per-frame windowing / VTS / exposure over I2C while streaming, and kernel drivers

### Takeaway
All candidates have Raspberry Pi kernel drivers: imx219, ov5647, imx708, imx477 (which also covers imx378), imx290 (which also covers imx327/imx462), and imx519 (upstream since 2023). None of these drivers uses group hold or exposes an arbitrary crop, so the user's approach of writing registers directly over I2C is still needed. The IMX219 is the most hackable: its VTS, exposure and window registers are known, SMIA/CCS-style group hold is at 0x0104, and it has two hardware "frame banks" (A/B) that can be switched at frame boundaries, a near-ideal mechanism for per-frame ROI moves. The OV5647 uses OmniVision-style registers like the OV9281. The IMX708 and IMX477 register maps are not public.

### Cited Findings
- **imx219.c**
  - Writes the frame-length register at 0x0160 on VBLANK changes, exposure at 0x015A, and line length at 0x0162.
  - Controls are written to hardware while streaming; when not streaming they are applied at stream start.
  - **No group hold** is used.
  - Crop is derived from the format and centered; there is no `set_selection`, so the crop is not user-settable.
  — [imx219.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx219.c)
- The CCS (SMIA++) register list defines `grouped_parameter_hold` at 0x0104 (8-bit) and `frame_length_lines` at 0x0340. The IMX219 driver instead uses 0x0160 (renamed FRM_LENGTH_A in 2025), indicating the IMX219's bank-A register layout. — [CCS register list](https://sources.debian.org/src/linux/6.1.4-1/Documentation/driver-api/media/drivers/ccs/ccs-regs.asc); [imx219 FRM_LENGTH rename patch](https://lkml.iu.edu/hypermail/linux/kernel/2502.0/02734.html)
- **IMX219 frame banks:**
  - The 2021 driver rewrite defined `IMX219_REG_FRAME_BANK_CTRL 0x0150`, with bit 0 for enable and bit 1 for status, plus frame count at 0x0151 and fast tracking at 0x0152.
  - Bank bases are at 0x154 + 0x100 x n: "Frame Bank 0: Group "A" - 1: Group "B"".
  - The aim was to program "the other" bank and switch at the end of the current frame.
  - Reviewer Sakari Ailus said V4L2 cannot reconfigure on the fly ("You basically need to stop streaming"), so the feature was not merged.
  — [LKML 2021](https://lkml.iu.edu/hypermail/linux/kernel/2101.2/00490.html)
- **ov5647.c:** HTS (0x380C) and VTS (0x380E) are written through controls; group hold (0x3208) is not used. Register 0x3212 is written once, unlabelled, in the binned table. — [ov5647.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/ov5647.c)
- **imx708.c and imx477.c:** both write only 0x0100 (mode select) for streaming and never 0x0104. — [imx708.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx708.c); [imx477.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx477.c)
- **imx290.c:** fixed modes, no crop control, VMAX up to 0x3FFFF, HMAX up to 0xFFFF. — [imx290.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/imx290.c)
- Raspberry Pi notes that IMX219 register details are often under NDA, so it cannot offer support for them. — [6by9/raspiraw (search summary)](https://github.com/6by9/raspiraw)
- fork-raspiraw sets arbitrary IMX219/OV5647 registers from the command line and directs users to the "ov5647, imx219 or adv7282m data sheets". — [fork-raspiraw](https://github.com/Hermann-SW/fork-raspiraw)

### Inferences
- **IMX219 band-moving recipe, mirroring the OV9281 code:**
  1. Keep the V4L2 output height constant, using a custom mode with the desired band height, e.g. 640x96 or 1640x96 analog binned.
  2. Each frame, move the Y window start/end registers (the bank-A Y-address registers) to place the band.
  3. Adjust FRM_LENGTH (0x0160) for phase-locking to the 10 Hz pulse.
  4. Either wrap the writes in 0x0104 group hold (if the IMX219 honors CCS group hold, which is unverified) or write the inactive frame bank and toggle 0x0150 for an atomic switch at the frame boundary.

  Feasibility is high, but register addresses and semantics must be checked against a (leaked) IMX219 datasheet or experiments.
- Adding a custom IMX219 mode means patching `imx219.c` (a new mode-table entry with the chosen height). Unicam needs a fixed frame size per stream. This is a small, well-trodden patch: the 2021 rewrite already defined 640x80 analog-binned at VTS 481.
- The OV5647 is the second-best option to hack: OmniVision group hold (0x3208) and timing registers 0x3800–0x3815 follow the same family conventions as the OV9281. Its line time is about 2x worse, and the sensor is older and noisier.
- The IMX708 is the fastest per line among cheap options, but without a public register map a moving-ROI scheme would be reverse-engineering. It is usable as-is at 1536x864p120 through libcamera, but not as an ~800 fps band camera.

### Gaps
- Whether the IMX219 honors 0x0104 grouped_parameter_hold mid-stream is not documented in any source retrieved.
- Exact IMX219 window register addresses were not captured verbatim from a source. In the driver they are the X/Y address start/end registers near 0x0164–0x016B, but this was not confirmed here.
- Whether frame-bank switching works on the Pi with unicam, given that the frame size stays constant, has no public report.

## Q4. Color, NIR / IR-cut, and low-light behaviour

### Takeaway
Standard Camera Module 2 and 3 boards have an IR-cut filter, and NoIR versions exist. The HQ camera has a removable IR filter. Arducam's IMX462 boards come with fixed or motorized IR-cut. All are RGGB/BGGR Bayer sensors with small pixels: 1.12 µm on the IMX219 (2.24 µm when binned) and 1.4 µm on the IMX708, versus 3 µm on the OV9281. Expect a lower signal-to-noise ratio at 1 ms exposures than the current mono camera. The IMX462 "starlight" sensor is the low-light option but is capped at 60 fps in the mainline driver.

### Cited Findings
- Pixel sizes are 1.12 µm (IMX219), 1.4 µm (IMX708), 1.55 µm (IMX477) and 3.45 µm (IMX296 GS). NoIR variants exist for Camera Module 2 and 3. The HQ and GS cameras have a removable IR filter, and removing it "can't be reversed" and voids the warranty. — [Raspberry Pi camera docs](https://www.raspberrypi.com/documentation/accessories/camera.html)
- Camera Module 3 is offered "with or without an infrared filter" in standard and wide versions. — [Raspberry Pi Camera Module 3 product page](https://raspberrypi.com/products/camera-module-3)
- The ov5647 driver's default format is 2x2 binned 640x480 SBGGR10 (BGGR Bayer). — [ov5647.c](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.12.y/drivers/media/i2c/ov5647.c)
- The IMX462 B0444 module has a fixed IR-cut and a 141° M12 lens; the B0423 has a motorized IR-cut. — [Arducam B0444](https://www.arducam.com/product/2mp-imx462-color-ultra-low-light-starvis-camera-module-with-141h-wide-angle-m12-lens-for-raspberry-pi/); [Arducam B0423](https://www.arducam.com/product/arducam-2mp-ultra-low-light-starvis-imx462-motorized-ir-cut-camera-for-raspberry-pi/)
- In Hermann's practice, high-fps IMX219 capture with very short exposures needs very strong light (~5000 lm for 12 µs). — [Hackaday comments](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera)

### Inferences
- **For color detection** of a distinctively colored ball, the IR-cut (standard) version is preferable. A NoIR board would wash out hue under incandescent or halogen lamps, which emit strongly in the NIR.
- **IMX219 analog 2x2 binning** sums charge from same-color pixels, which effectively makes 2.24 µm pixels and helps low-light behaviour at high frame rates. Digital binning (10-bit 1640x1232) averages after readout and gives less SNR benefit.
- **At 800 fps** the maximum exposure is about 1.2 ms. With the ~1/3 color-filter loss and smaller pixels, the color camera will need higher analog gain than the OV9281 under the same lamps. Detection should rely on chromaticity (e.g. R/(R+G+B) or a hue threshold) rather than brightness.

### Gaps
- No quantitative low-light comparison (e.g. SNR at 1 ms, or lux thresholds) between the IMX219, IMX708, OV5647 and IMX462 was found.
- The IMX462's NIR sensitivity advantage is widely claimed but no datasheet figure was retrieved here.

## Q5. Approximate prices

### Takeaway
Camera Module 3 starts at $25 (wide version $35), within the 50 CHF budget. Camera Module 2 launched at $25, and IMX219 clones are typically cheaper (not verified here). Arducam's IMX462 boards cost about $40–60, at or over budget. The HQ camera plus a lens is over budget.

### Cited Findings
- Camera Module 3 is "available from $25". At launch, the wide version was reported at $35. Retail examples: Hackster $26.95 (standard) and $37.95 (wide), SparkFun $32.95, DigiKey $38.98. — [Raspberry Pi product page](https://raspberrypi.com/products/camera-module-3); [Raspberry Pi news](https://www.raspberrypi.com/news/new-autofocus-camera-modules/); [Hackster](https://hackster.io/products/buy/102464); [SparkFun](https://www.sparkfun.com/raspberry-pi-camera-module-3.html)
- Camera Module 2 cost $25 at launch; no current price was found in the search results. — [Raspberry Pi news](https://www.raspberrypi.com/news/new-autofocus-camera/)
- Arducam IMX462 prices: B0444 at about ¥9,394 / ~$39.99 (Switch Science); B0423 with motorized IR-cut at $59.99 (Arducam); third-party listings at $63.99–$82.68 (Newegg). — [Switch Science](https://www.switch-science.com/collections/all/products/9985); [Arducam B0423](https://www.arducam.com/product/arducam-2mp-ultra-low-light-starvis-imx462-motorized-ir-cut-camera-for-raspberry-pi/); [Newegg](https://www.newegg.com/p/3C6-0688-01A79)
- Robert Elder calls the OV5647 v1 board a "$6 camera". — [Robert Elder blog](https://blog.robertelder.org/recording-660-fps-on-raspberry-pi-camera/)

### Inferences
- **Recommended fit:** an IMX219 clone (or an older official v2 board that is definitely IMX219, not the new IMX355 revision) is the best match. It is cheap, color with IR-cut, has the shortest known line time among hackable sensors (9.45 µs binned), a known VTS register, frame banks for atomic per-frame updates, and documented 640x75 at about 1000 fps. Camera Module 3 is the "works out of the box at 120 fps with autofocus" fallback, but is hard to push further.

### Gaps
- Current EU/CH street prices for IMX219 and OV5647 clones, IMX708 boards and the HQ camera were not checked; another researcher covers shop availability.
- The HQ camera's current list price was not retrieved here.
