# Why the IMX219 is the right camera for the tracker

**Waveshare 8MP IMX219, 79.3° (SKU 26184): CHF 26.90 at [Bastelgarage](https://www.bastelgarage.ch/8mp-imx219-kamera-79-3-fov-fur-raspberry-pi-5), in stock.**

The surviving OV9281 already does the fast following, at ~805 fps on the Pi 4B. What the rig lacks is a camera that can say **"that is the object"**. The IMX219 adds that: colour, 8 megapixels, and a band mode that has been measured at over 1000 fps. All of that for less than another copy of the camera we already have.

## It sees what the current cameras cannot: colour
Every problem in our detection logs comes from one thing: the detector sees only brightness. Anything darker than the wall competes with the ball. Colour gives the detector a second, independent cue.

- **Shadows:** a shadow is the wall's colour, only darker. A coloured ball is a different colour. Shadows that today merge with the ball (as dark as 0.4–0.5 of the wall) can be told apart from it.
- **Hands and people:** skin has a narrow range of colours. A green or blue ball is nowhere near it. That deals with most of the ~4 extra blobs per frame from the person holding the string, and with the hands that slip under the size limit.
- **Laser glare,** 60 % of camera A's misses: a laser is a single colour. In the other colour channels the ball's outline stays clean, so the glare that blinds a mono camera can be ignored.
- **Lamp flicker:** the 100 Hz flicker changes how bright the scene is, not its colour ratios. A colour test does not see it at all, so no per-frame flicker correction is needed.
- **The dim wall:** a mono camera needs a lit wall to see a dark ball against it. A brightly coloured ball stands out against a dark wall too. The rig's biggest light problem, 77 % of the frame too dark, stops mattering for detection.
- **Motion streaks:** a blurred ball keeps its colour even when the blur has washed out its brightness contrast.
- **Laser spot for calibration:** "bright *and* the laser's colour" finds the spot for the galvo zero without confusing it with lamps or white objects.

## Up to 2.7× the detail on a distant ball
The IMX219 has 8 MP (3280 × 2464) behind the same 2.85 mm focal length as the OV9281. For a ball at 2.5 m:

| Camera and mode | Ball diameter |
|---|---|
| OV9281, 640×400 (camera B today) | ~8 px |
| OV9281, 1280×800 | ~15 px |
| IMX219, 1640×1232 | ~20 px |
| **IMX219, full 8 MP** | **~41 px** |

Detection at 2–2.6 m is where recall drops today (87 %). With nearly three times the pixels across the ball at full resolution, a distant ball is no longer a few pixels in the noise. The 8 MP is also there for calibration images and labelling recordings.

## Fast when you need it: over 1000 fps
The IMX219 is one of the best-documented high-speed sensors in the Raspberry Pi world:
- **1007 fps at 75 rows and 841 fps at 96 rows,** measured on a stock Pi ([Hackaday](https://hackaday.com/2020/03/11/getting-1000-fps-out-of-the-raspberry-pi-camera)).
- **9.45 µs per row** in binned mode, as fast as the OV9281's band rates at the band heights the tracker already uses.
- A 2021 driver rewrite already defined a **640×80 "1000 FPS" mode** ([LKML](https://lkml.iu.edu/hypermail/linux/kernel/2101.2/00490.html)).
- The frame-length (0x0160), exposure (0x015A) and gain (0x0157) registers are known, and the sensor has two hardware register banks, made for changing settings at a frame boundary.

So it does both things we asked for: a detailed colour view to find the object, and a high-frame-rate band to keep up once it is found.

## Rolling shutter, turned into an exact timestamp
The IMX219 reads its rows at a fixed, known rate, so every detection gets the exact time of its own row:
- A 100-row band takes 0.95 ms from top to bottom.
- The ball itself covers ~30 rows, sheared by ~0.6 mm, less than the blur a 1 ms exposure already causes.
- Our EKF already fuses each measurement at its own time, so a per-row time is one line in the measurement model.

During acquisition, a 10 ms exposure integrates exactly one flicker period on every row, giving clean, band-free frames.

## The better acquisition design
With the IMX219 the two cameras each do what they are best at:
1. **The IMX219 finds the object:** whole colour frames, matching ball colour, size and shape. Few false candidates.
2. **The OV9281 confirms it:** it puts its 805 fps band on the candidate's ray.
3. **Both track:** the OV9281 in its fast band for the aim, the IMX219 in its band at hundreds of fps. The IMX219 keeps checking that the tracked blob still has the ball's colour, which stops the track sliding onto a hand, a shadow or a passer-by.

Fewer false candidates mean a faster first lock, faster re-locks after an occlusion and fewer wrong starts. In the planned blob score, colour is the one feature strong enough to pick out the ball on its own.

## Proven sensor, small price, low risk
- **Sony back-illuminated sensor,** the one in the Raspberry Pi Camera Module 2, and still among the most widely used Pi sensors.
- **In-tree driver** (`dtoverlay=imx219`), with years of use on the Pi 3B, where most of its high-speed records were set.
- **CHF 26.90, in stock,** CHF 2 cheaper than another OV9281.
- **Two different sensors fail in different ways.** Two identical cameras go blind on the same dim patch, the same flicker phase and the same glare. A colour camera next to a mono one covers the other's weak spots.
- **It answers a real question.** For the first time the rig can compare colour and mono detection on the same scene.

## Order it
**[8MP IMX219 Kamera 79.3 FOV für Raspberry Pi 5](https://www.bastelgarage.ch/8mp-imx219-kamera-79-3-fov-fur-raspberry-pi-5), CHF 26.90.** Pair it with a fluorescent green or orange ball. The camera's colour is what makes it reliable to find the ball before the fast tracking starts.
