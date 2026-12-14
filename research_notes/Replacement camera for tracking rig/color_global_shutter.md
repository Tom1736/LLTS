# Color global-shutter MIPI CSI-2 camera modules for Raspberry Pi 3B / 4B (replacement for one OV9281 in the tracker)

Scope: color global-shutter sensors/modules that plug into the Pi 15-pin CSI port, judged against the tracker's needs: color detection of the ball, ROI/band high-fps mode, per-frame register control over I2C, frame-sync/trigger, budget under 50 CHF. Research date 2026-12-08. Shop availability is covered by another researcher; prices here are manufacturer/list or single retailer snapshots.

## Which color global-shutter modules exist for Pi CSI, and what are their specs?

### Takeaway
There are four realistic color global-shutter families for a Pi CSI port: (1) Sony IMX296 color (Raspberry Pi Global Shutter Camera at $50, plus Arducam/Waveshare variants at about $80), (2) OmniVision OV9782 (color twin of the OV9281, 1280x800, 3 um), which is hard to find as a Pi-ready 15-pin module, (3) Arducam Pivariety AR0234 (2.3 MP, about GBP 105), and (4) Arducam Pivariety OG02B10 (2 MP, partly discontinued). Only the IMX296 has a native Raspberry Pi kernel driver that outputs Bayer color. Only the official RPi GS camera is at or under the 50 CHF budget at list price.

### Cited Findings

**Sony IMX296 color: Raspberry Pi Global Shutter Camera (official)**
- Launched at $50 ("available now at $50"). The sensor is a Sony IMX296, 6.3 mm diagonal, 1.6 MP — [Raspberry Pi news](https://www.raspberrypi.com/news/new-raspberry-pi-global-shutter-camera/)
- Specs: 1456 x 1088 pixels, video mode 1456x1088p60, 1/2.9" optical size, 3.45 x 3.45 um pixels, C/CS lens mount, max exposure 15.5 s, no NoIR version. It has an IR filter (Hoya CM500) that cannot be refitted once removed, and removing it voids the warranty — [Raspberry Pi camera hardware docs](https://www.raspberrypi.com/documentation/accessories/camera.html); [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- Minimum exposure is about 29–30 us, per David Plowman and Liz Upton in the comments on the launch post — [Raspberry Pi news](https://www.raspberrypi.com/news/new-raspberry-pi-global-shutter-camera/)
- Lens: C/CS only, no M12. RPi suggests a 6 mm CS wide-angle lens (45° x 34° FOV) or a 16 mm C telephoto (17.8° x 13.4°) — [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- It outputs color Bayer data. Hermann-SW's GScrop logs on the GS camera show SBGGR10/SRGGB10 formats — [GScrop gist](https://gist.github.com/Hermann-SW/e6049fe1a24fc2b5a53c654e0e9f6b9c). The RPi kernel imx296 driver supports both color (MEDIA_BUS_FMT_SBGGR10_1X10) and mono (Y10) variants by reading a sensor-info mono bit — [raspberrypi/linux imx296.c](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/i2c/imx296.c)
- Frame rate at full resolution is about 60 fps: FRAMOS gives "60.4 FPS (1-Lane)" for the IMX296 module — [FRAMOS FSM-IMX296 datasheet](https://www.mouser.com/datasheet/2/1051/Framos_07072023_FSM_IMX296_Datasheet-3225657.pdf)

**Sony IMX296 color: third-party variants**
- Arducam B0445, "1.58MP IMX296 Color Global Shutter Camera Module with M12 Lens for Raspberry Pi". It has an integral IR-cut filter, 1440x1080 RAW10 at 60 fps, and an M12 lens (6 mm focal length, 55°(D) x 45°(H) x 33°(V)). It supports Pi 3/4/5/Zero/CM3/CM4, and a 15-to-22-pin cable is included. One retailer price was about $80.92 — [Arducam product page](https://www.arducam.com/product/1-58mp-imx296-color-global-shutter-camera-module-with-m12-lens-for-raspberry-pi/); [RobotShop](https://robotshop.com/products/arducam-158mp-imx296-color-global-shutter-camera-module-m12-lens-rpi). Note: the listing calls the color filter "Quad-Bayer", and Arducam's docs give a 3.4 um pixel versus 3.45 um elsewhere. Both look like listing errors, because the RPi driver treats IMX296 color as standard SBGGR10.
- Arducam IMX296 docs page (native camera, same driver as RPi GS) — [Arducam docs 1.58MP IMX296](https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Global-Shutter/1.58MP-IMX296/)
- Waveshare "IMX296 Global Camera (A)", SKU 32501: color, 1456x1088, 3.45 um, RAW10, C/CS mount with adapter, integrated IR filter. Listed at $82.99 and marked DISCONTINUED — [Waveshare product page](https://www.waveshare.com/product/raspberry-pi/cameras/global-shutter-cameras/imx296-global-camera-a.htm)
- Waveshare IMX296-130 BW is mono (not relevant for color) — [Waveshare](https://www.waveshare.com/product/imx296-130-bw-camera.htm)
- Inno-Maker sells an IMX296 board ("CAM-IMX296") whose manual advertises hardware trigger and strobe support, at 60.3 fps — [Inno-Maker CAM-IMX296 HW manual V1.6](https://makerselectronics.com/wp-content/uploads/2025/07/CAM-IMX296-HW-Manual_V1.6.pdf)

**OmniVision OV9782 (color twin of OV9281/OV9282)**
- OmniVision product brief: 1/4", 1280x800 at 120 fps and VGA at 180 fps with 2-lane MIPI and DVP. It has 3 x 3 um OmniPixel3-GS pixels and an active array of 1296 x 816. It outputs 8/10-bit RAW, has a 26.78° CRA, and is sold as a COB package ("OV09782-GA4A (color...)"). The brief lists ROI selection and context switching ("some of the camera settings to change dynamically as fast as alternating frames"), frame synchronization, FSIN / STROBE / ROI[1:0] / CONTEXT pins, cropping, windowing, and fast mode switching. Supported image sizes are 1280x800, 1280x720, 640x480 and 640x400. It also lists "2x2 monochrome binning" and "2:1 and 4:1 monochrome subsampling" — [OmniVision OV9782 product brief v1.0, March 2025](https://ovt.com/wp-content/uploads/2025/03/OV9782-PB-v1.0-WEB.pdf)
- Arducam's "Global Shutter Camera for Raspberry Pi" page lists the OV9782 as the color version of the OV9281: 1 MP, 1280x800, "up to 60fps at 1280x800" in MIPI 1-lane mode — [Arducam global shutter overview](https://www.arducam.com/global-shutter-camera-for-raspberry-pi/)
- Arducam's OV9782 MIPI modules are mainly DepthAI/OAK versions with 20-pin or 22-pin connectors, not Pi 15-pin. The 20-pin OAK-FFC version is marked discontinued — [Arducam OV9782 22pin DepthAI](https://www.arducam.com/product/arducam-1mp-ov9782-global-shutter-color-mipi-camera-module-22pin-for-depthai-oak-dm1090ffc); [Arducam 20pin (discontinued)](https://www.arducam.com/blog/product/arducam-1mp-ov9782-global-shutter-color-mipi-camera-module-20pin-for-depthai/)
- The Arducam B0331 quad kit (four OV9782 + CamArray HAT) warns that its OV9782 modules are a special version that "cannot be used on Raspberry Pi or Jetson directly" without the HAT — [Arducam B0331](https://www.arducam.com/blog/product/arducam-1mp4-quadrascopic-camera-bundle-kit-for-raspberry-pi-nvidia-jetson-four-ov9782-global-shutter-color-camera-modules-and-camarray-camera-hat-b0331/)
- Arducam's docs page for the OV9281/OV9282 does not mention the OV9782. It describes only the monochrome sensors and gives `dtoverlay=ov9281,arducam` — [Arducam docs 1MP OV9281](https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Global-Shutter/1MP-OV9281-OV9282/)
- Waveshare's global-shutter category lists only mono OV9281 modules (OV9281-110 at $25.99, OV9281-160 at $29.99), IMX296 mono and color, and the RPi GS camera. No OV9782 is listed — [Waveshare global shutter cameras](https://www.waveshare.com/product/raspberry-pi/cameras/global-shutter-cameras.htm); [Waveshare IMX296 (A) page](https://www.waveshare.com/product/raspberry-pi/cameras/global-shutter-cameras/imx296-global-camera-a.htm)
- Generic Chinese OV9782 MIPI CSI modules exist on Made-in-China and AliExpress, but their pinouts and connectors are not standardised — [Made-in-China listing](https://sincerefirst.en.made-in-china.com/product/dpFUXYhvwbVK/China-Global-Shutter-Omnivision-Ov9782-CMOS-Mipi-Csi-Camera-Module-for-IoT-Vision-Smart-Wearables.html); [AliExpress search](https://de.aliexpress.com/w/wholesale-ov9782.html)
- USB contrast: Arducam B0385 is a UVC OV9782 board (100–120 fps, M12), "UVC-compliant", and needs no drivers on a Pi — [Arducam B0385 product](https://www.arducam.com/product/120fps-global-shutter-color-usb-camera-board-1mp-ov9782-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi-arducam/); [B0385 datasheet (1280x800, 3 um, 1/4")](https://core-electronics.com.au/attachments/localcontent/B0385_OV9782_Global_Shutter_UVC_Camera_Datasheet_19190316e78.pdf)

**onsemi AR0234 color: Arducam Pivariety B0353**
- Sensor: 2.3 MP, 1920x1200, 3 um pixels, 1/2.6", RAW10, 2-lane MIPI. Modes: 1920x1200 at 60 fps (sensor) or 30 fps with the ISP, 1920x1080 at 60/30, and 1280x720 at 120 fps (sensor) or 60 fps with the ISP. Lens: M12, 3.6 mm, F3.0, integral 650 nm IR filter. FOV is inconsistent (the spec table says 120°D/90°H/75°V, the detailed table says 90°H x 56°V). It has an external trigger for multi-camera sync. It runs only through libcamera — [Arducam AR0234 docs](https://docs.arducam.com/Raspberry-Pi-Camera/Pivariety-Camera/AR0234/); [Core Electronics listing](https://core-electronics.com.au/arducam-full-hd-color-global-shutter-camera-for-raspberry-pi.html)
- Supports Pi 5, 4B, 3B+, Zero/Zero 2 W and CM3/4/5 — [Arducam B0353 product page](https://www.arducam.com/product/arducam-full-hd-color-global-shutter-camera-for-raspberry-pi-2-3mp-ar0234-wide-angle-pivariety-camera-module-b0353/)
- Price: GBP 105.60 at The Pi Hut (sale price, low stock). Arducam's stereo pair kit is $259.99 — [The Pi Hut](https://thepihut.com/products/arducam-pivariety-ar0234-full-hd-colour-global-shutter-camera-for-raspberry-pi); [Arducam stereo kit](https://www.arducam.com/?p=101194)

**OmniVision OG02B10 color: Arducam Pivariety B0348**
- 1600 x 1300, 3 x 3 um, 1/2.9", color, M12 mount, 650 nm IR-cut, 85° x 69° FOV, external trigger, Pivariety with ISP. A 60 fps figure at 1600x1300 is given only for the older Jetson version of the module — [Arducam global shutter docs](https://docs.arducam.com/Raspberry-Pi-Camera/Global-Shutter-Camera/Global-Shutter-Camera/); [Arducam B0348 listing](https://www.arducam.com/?p=73466); [OmniVision OG02B](https://www.ovt.com/products/og02b/)
- Availability is mixed: The Pi Hut marks the Pivariety OG02B10 "[discontinued]", while RobotShop and Welectron still list it — [The Pi Hut](https://thepihut.com/products/arducam-pivariety-global-shutter-og02b10-2mp-colour-camera-module-for-raspberry-pi); [Welectron B0348](https://www.welectron.com/Arducam-B0348-2MP-Global-Shutter-OG02B10-Color-Camera-Modules-Pivariety)

**Mono-only, so excluded**
- OV2311 (Arducam B0381) and OV7251 are mono-only for Pi — [Arducam global shutter docs](https://docs.arducam.com/Raspberry-Pi-Camera/Global-Shutter-Camera/Global-Shutter-Camera/)

### Inferences
- **Under 50 CHF:** the only color global-shutter CSI candidate at list price is the Raspberry Pi GS camera ($50, with the 6 mm CS lens as an extra cost). An OV9782 bare module from AliExpress might also fit, but it carries pinout and driver risk.
- **50–150 CHF:** this buys the Arducam IMX296 color with an M12 lens (about $81), which is the same sensor and driver as the RPi GS but smaller, or the AR0234 Pivariety (about GBP 106), which is 2.3 MP with 120 fps at 720p but locked into Arducam's libcamera/Pivariety stack.
- **Pivariety (AR0234, OG02B10):** these modules use an Arducam bridge plus a libcamera-only driver. The user's approach of writing sensor registers directly over I2C to move the ROI band every frame is very unlikely to work with them. This is inferred from "Pivariety with ISP" and "only with libcamera"; I did not verify the details of the bridge.
- **Optics:** the IMX296's 3.45 um pixels are larger than the OV9782's 3 um, and its optical format is bigger (1/2.9" vs 1/4"). That gives better SNR per pixel at 1 ms exposure, which helps color detection under lamps.

### Gaps
- I found no current Pi-ready, 15-pin OV9782 module from Arducam, Innomaker or Waveshare with a confirmed SKU and price. Arducam's overview mentions the OV9782 for Pi, but its product listings are DepthAI 20/22-pin versions, one of them discontinued.
- I could not confirm Innomaker's color/mono status for its CAM-IMX296.
- I found no hobby-priced Pi CSI modules with IMX264/IMX273 (Sony Pregius color). Industrial vendors such as Vision Components sell MIPI modules with these sensors, but I did not verify Pi compatibility or prices. They are likely far above 150 CHF.
- I could not reach the OG02B10 Pivariety frame-rate table, because Arducam's product page returned 403.

## High-fps capability (ROI/cropping/binning) with concrete numbers

### Takeaway
The IMX296 (RPi GS camera) has documented high-fps operation by vertical cropping: 536 fps at 128x96, 224x96 and 1456x96, and about 400 fps at 688x136, on Pi 4B and Pi 5. Because line time is fixed (HMAX = 1100 at 74.25 MHz, about 14.8 us per line), fps depends only on row count, so a full-width 96-row band runs as fast as a narrow one. The OV9782 has the same ROI/windowing feature set as the OV9281, but its binning and subsampling are monochrome only. Color high-fps therefore has to come from row-band windowing, as the existing code already does.

### Cited Findings
- Hermann-SW's GScrop script sets the IMX296 crop via `media-ctl --set-v4l2` (SBGGR10_1X10, crop centred on the sensor). Reported results — [GScrop gist](https://gist.github.com/Hermann-SW/e6049fe1a24fc2b5a53c654e0e9f6b9c):
  - 128x96 on a **Pi 4B**: average 536 fps, 0 frame skips. With a 29 us shutter it also averaged 536 fps over 1054 frames.
  - 224x96 on a Pi 5: 534.7 fps average.
  - 688x136 on a Pi 5: about 400–402 fps average, with occasional skips. A two-camera run gave 400.0 / 404.2 fps.
  - 1456x96 (full width) at 536 fps: the author reports that frameskip-free capture is possible.
  - Width and height must be even. Pi 3 is not mentioned or tested.
- In the RPi imx296 driver, HMAX is fixed to 1100 in units of a 74.25 MHz clock, and the comment says "Horizontal blanking is fixed, regardless of the crop width". Crop is applied by writing the FID0_ROIPH1/ROIPV1/ROIWH1/ROIWV1 registers when streaming starts. The driver also says "Binning does not seem to work on either mono or colour sensor variants" and disables binned modes — [raspberrypi/linux imx296.c (rpi-6.12.y)](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/i2c/imx296.c)
- The RPi GS docs say the sensor's resolution is low enough to use natively and list no official crop/high-fps modes — [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html)
- OV9782: 1280x800 at 120 fps and VGA at 180 fps (2-lane). It supports ROI selection, cropping and windowing, and its binning and subsampling are described as "monochrome" — [OV9782 product brief](https://ovt.com/wp-content/uploads/2025/03/OV9782-PB-v1.0-WEB.pdf). On a Pi in 1-lane mode, Arducam quotes up to 60 fps at 1280x800 — [Arducam overview](https://www.arducam.com/global-shutter-camera-for-raspberry-pi/)
- AR0234 (Pivariety): 1280x720 at 120 fps at the sensor, or 60 fps through the ISP path. No ROI/crop modes are documented — [Arducam AR0234 docs](https://docs.arducam.com/Raspberry-Pi-Camera/Pivariety-Camera/AR0234/)

### Inferences
- **IMX296 timing:** line time = 1100 / 74.25 MHz ≈ 14.81 us. 536 fps (1.866 ms) at 96 rows implies about 126 line-times per frame, i.e. about 30 lines of minimum vertical overhead. By that arithmetic (not measured):
  - a 48-row band would run at about 1.16 ms, roughly 860 fps;
  - a 240-row band at about 3.99 ms, roughly 250 fps;
  - full frame (1088 rows) at about 60 fps.
  So a band mode comparable to the current OV9281's 805 fps is plausible only for bands under about 55 rows.
- **IMX296 band moves:** the stock driver sets the ROI only at stream start. Moving the band every frame would need direct I2C writes to the FID0_ROI registers while streaming, and I found no evidence that these update live or have a register-hold mechanism.
- **IMX296 line length:** it is fixed, so cropping width gives no speed gain. Only row count matters, which matches the existing row-band design.
- **OV9782:** a color sensor cannot use the "monochrome" 2x2 binning or subsampling without destroying the Bayer pattern. Color high-fps must use windowing, which is exactly what the existing 0x3800–0x3807 band code does. Expect frame rates similar to the OV9281 at the same band height, since both share the 1296x816 array and the same pixel and readout architecture (inference from identical product brief specs).

### Gaps
- I found no published measurement of OV9782 frame rates at small row bands on a Pi.
- I found no test of IMX296 cropping on a Pi 3B. Unicam on a Pi 3B should handle a 1-lane sensor, but this is unverified.
- I found no source on whether the IMX296 ROI registers can be changed mid-stream, or on a group-hold register.

## Is the OV9782 register-compatible with OV9281, and is there a kernel driver?

### Takeaway
No source explicitly states register compatibility. The product brief shares the OV9282 template (same array, pixel, CRA, pins FSIN/STROBE/ROI/CONTEXT), so near-identical registers are likely. The kernel ov9282 driver (used by `dtoverlay=ov9281`) has no OV9782 compatible and reports only mono formats (Y10/Y8). It also has FSIN external-trigger support in the RPi branches. Arducam claims the OV9782 works with the official RPi V4L2 driver.

### Cited Findings
- The OV9782 brief's second page reuses the OV9282 header and specs: active array 1296x816, 1280x800 at 120 fps, 3 um, CRA 26.78°, 8/10-bit RAW, 2-lane MIPI + DVP. Its block diagram shows the FSIN, STROBE, ROI[1:0] and CONTEXT pins and an SCCB interface — [OV9782 product brief](https://ovt.com/wp-content/uploads/2025/03/OV9782-PB-v1.0-WEB.pdf)
- The RPi kernel ov9282.c (rpi-6.12.y and rpi-6.18.y) has only these compatibles: `ovti,ov9281` and `ovti,ov9282`. It enumerates only MEDIA_BUS_FMT_Y10_1X10 / Y8_1X8. It uses window registers 0x3800–0x380B, HTS 0x380C, frame-length (VTS) 0x380E, and a group-hold register. Its mode tables include 1280x800, 1280x720 and 640x400 — [raspberrypi/linux ov9282.c rpi-6.18.y](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/drivers/media/i2c/ov9282.c)
- The same RPi driver has FSIN external trigger mode: a `trigger-mode` DT property, `ov9282_apply_trigger_config()` using TIMING_23 (0x3823), "1 frame per trigger", "External trigger snapshot", and the sensor "stay[s] in standby mode and wait[s] for trigger signal" — [raspberrypi/linux ov9282.c rpi-6.18.y](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/drivers/media/i2c/ov9282.c)
- The RPi overlay README (rpi-6.18.y) has `dtoverlay=ov9281` and `imx296` overlays, but no ov9782 overlay — [raspberrypi/linux overlays README rpi-6.18.y](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/arch/arm/boot/dts/overlays/README)
- Arducam: "OV7251, OV9281, OV9282, OV9782, AR0234, OV2311, and OG02B10 sensors work with the official V4L2 driver, which Raspberry Pi merged into its kernel tree" — [Arducam global shutter docs](https://docs.arducam.com/Raspberry-Pi-Camera/Global-Shutter-Camera/Global-Shutter-Camera/)
- Mainline history:
  - Intel added the ov9282 driver in 2021 — [lore.kernel.org](https://lore.kernel.org/linux-media/20210527142145.173-7-martinax.krasteva@linux.intel.com/)
  - Alexander Stein added OV9281 support ("quite similar to OV9282") in 2022 — [lore.kernel.org OV9281 support v4](https://lore.kernel.org/all/8015285b-940b-503a-159e-66f10a34a999@linaro.org/T/)
  - Dave Stevenson's 16-patch series made it usable with libcamera — [patchwork](https://patchwork.kernel.org/project/linux-media/cover/20221028160902.2696973-1-dave.stevenson@raspberrypi.com)
  - A March 2026 series converts it to CCI helpers and the streams API, tested on Pi 5 — [LKML v4 0/3](https://lkml.iu.edu/hypermail/linux/kernel/2603.0/07953.html)
  - None of these mention the OV9782.
- An Arducam forum thread shows a Pi camera tool listing a 1280x800 raw8 mode for the OV9782 (via search summary) — [Arducam forum](https://forum.arducam.com/t/need-help-configuring-ov9281-b0162/1777)

### Inferences
- **Using the existing setup:** if an OV9782 module with the RPi 15-pin pinout is plugged in with `dtoverlay=ov9281`, the stream would likely arrive labelled Y10 (mono) but actually contain Bayer data. The user's custom V4L2/I2C code (fastcam.c) would then need to debayer itself. libcamera would treat it as mono, which does not matter for the custom pipeline.
- **Register writes:** the band-move writes (0x3800–0x3807 window, 0x380E VTS, group hold) are very likely to work unchanged, given the shared template and identical feature list. This is unverified.
- **Bayer phase:** the window start should be kept even so the Bayer phase stays constant when moving the band.

### Gaps
- No source gives the OV9782 chip ID. The ov9282 driver checks the ID at probe; if the OV9782 reports a different ID, probe would fail without a patch.
- I could not obtain a full OV9782 datasheet or register map, as they are under NDA.

## External trigger / sync pins

### Takeaway
The RPi GS camera (IMX296) has a documented external trigger (XTR, 1.8 V, frame rate equals pulse rate, exposure equals low-pulse width + 14.26 us) and XVS/XHS source-sink sync. The OV9782 has an FSIN pin, and the RPi ov9282 driver supports FSIN trigger mode. The AR0234/OG02B10 Pivariety modules advertise external trigger, but their trigger details were not documented on the pages I could read.

### Cited Findings
- RPi GS external trigger — [RPi GS camera docs](https://www.raspberrypi.com/documentation/accessories/global-shutter-camera.html):
  - Pulse the XTR pad; multiple cameras can share one pulse. If Q2 is fitted, remove R11 (which connects GP1 to XTR).
  - XTR is a 1.8 V input (example divider: 1.5 kΩ series and 1.8 kΩ to GND).
  - Exposure = low pulse width + 14.26 us; frame rate = pulse frequency.
  - Enable it with `dtoverlay=imx296,always-on`, `camera_auto_detect=0` and `echo 1 > /sys/module/imx296/parameters/trigger_mode`.
  - Sync mode instead ties XVS, GND and XHS together with a solder bridge on the sink's MAS pad. RPi recommends the external trigger over sync mode.
- The imx296 driver has a module parameter `trigger_mode` ("0=default, 1=XTRIG") — [raspberrypi/linux imx296.c](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/i2c/imx296.c)
- The OV9782 has FSIN and STROBE pins and "support for frame synchronization" — [OV9782 product brief](https://ovt.com/wp-content/uploads/2025/03/OV9782-PB-v1.0-WEB.pdf). The RPi ov9282 driver implements FSIN trigger mode — [ov9282.c rpi-6.18.y](https://github.com/raspberrypi/linux/blob/rpi-6.18.y/drivers/media/i2c/ov9282.c)
- AR0234 and OG02B10 Pivariety modules have "external trigger function ... synchronized streaming" — [Arducam overview](https://www.arducam.com/global-shutter-camera-for-raspberry-pi/); [Arducam AR0234 docs](https://docs.arducam.com/Raspberry-Pi-Camera/Pivariety-Camera/AR0234/)
- Inno-Maker CAM-IMX296 advertises "Support Hardware Trigger And Strobe" — [Inno-Maker manual](https://makerselectronics.com/wp-content/uploads/2025/07/CAM-IMX296-HW-Manual_V1.6.pdf)

### Inferences
- **IMX296 trigger mode:** this suits the tracker's 10 Hz reference phase-lock, since a Pi GPIO-derived pulse train sets both frame timing and exposure. But exposure becomes tied to the pulse low time, and frame rate is limited by the cropped readout time. The VTS-adjust phase-lock approach used today would map to the IMX296 VMAX register (0x3010) in free-run mode.
- **Pulse levels:** the GS camera needs 1.8 V level shifting from the Pi's 3.3 V GPIO.

### Gaps
- I found no documentation of where the FSIN pin is exposed on any Pi-format OV9782 board.
- I found no pinout or voltage documentation for the Pivariety trigger.
