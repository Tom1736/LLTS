# Electronics platform (2026-12-08)
A single-piece, open-truss 3D-printed platform that holds all remaining LLTS electronics behind the existing camera/galvo/laser head mount ([`../head-mount/`](../head-mount/README.md)).

- **Attaches directly to the head mount:** replaces the two loose wedge feet (`foot_left`, `foot_right`) with integrated 15° tilted feet and press-fit pegs that plug straight into the head's 4 underside peg holes.
- **No screws, no glue, no extra hardware:** boards snap onto split corner posts or spring-loaded clips; the breadboard snaps into a quick-release flexure cradle and pops out by hand.
- **Little material:** open `6.5 × 4.2 mm` truss skeleton with hollow board seats — `82.2 cm³` outer volume (~55–65 g of filament at 15–20 % infill), prints flat in one piece on a 256 × 256 mm Bambu bed with **no supports**.
- **Cable-aware layout:** both Raspberry Pis are oriented with USB/Ethernet facing back (`-Y`) and CSI slots aligned directly behind the two OV9281 cameras (`X = ±82.7 mm`), so both stiff 13 cm CSI ribbons form smooth, untwisted 2D arches (~110 mm path, ~20 mm slack) that never tug on the calibrated cameras.

| Assembly | Platform only |
|---|---|
| ![assembly](preview_assembly.png) | ![platform](preview_platform.png) |
| ![top view](preview_top.png) | ![clip test strip](preview_clips.png) |

## Footprint and fit
| | Value |
|---|---|
| Overall print size | `234.4 × 226.9 × 22.8 mm` (fits 256 × 256 mm Bambu A1 / P1 / X1 bed) |
| Outer volume / est. filament | `82.2 cm³` / ~55–65 g (PETG or PLA, 3 walls, 15–20 % gyroid infill) |
| Head attachment | Integrated 15° wedge feet at `X = −82.5 mm` and `X = +10.0 mm` (exact match to `llts_head.scad`) |
| Supports required | None (all clip barbs, cable guides, and breadboard lips use ≥ 45° chamfers) |

## How each board is held

| Hardware | Dimensions used | Mounting mechanism | Notes |
|---|---|---|---|
| **Raspberry Pi 3B** (Cam A) | `85.0 × 56.0 mm`, holes `58.0 × 49.0 mm` (Ø2.75 mm) | 4 corner split snap-posts (`9.5 mm` standoff) | USB/Eth facing `-Y`, micro-USB power on outer left (`-X`), GPIO facing inward (`+X`), CSI aligned at `X = −82.7 mm` |
| **Raspberry Pi 4B** (Cam B + DAC) | `85.0 × 56.0 mm`, holes `58.0 × 49.0 mm` (Ø2.75 mm) | 4 corner split snap-posts (`9.5 mm` standoff) | USB/Eth facing `-Y`, USB-C power facing a `34.2 mm` open corridor (`-X`), GPIO on outer right (`+X`), CSI aligned at `X = +82.7 mm` |
| **ZJ15K Galvo driver** | `64.0 × 60.0 mm` black aluminum L-bracket base (`~3 mm` plate) | Open seat + 4 corner stops + 2 side snap-clips | Side clips hook over the 3 mm aluminum baseplate into the 5 mm air gap below the green PCB; spread a finger tab to lift out. Heatsink faces `+Y` (toward galvo), 8 blue trimpots face `-Y` |
| **±12 V Open-frame PSU** (`HT-12V25W-181204-V1.0`) | `84.0 × 52.0 mm`, holes `76.5 × 45.0 mm` (Ø3.3 mm) | 4 compliant corner split snap-posts (`10.5 mm` standoff) | Flex arms absorb ±1 mm hole-pitch variance; 10.5 mm air gap under live traces; low divider wall to breadboard; **230 V AC wires exit out the back-left strain-relief guide**, away from all low-voltage boards |
| **400-pt half-size breadboard** | `82.0 × 54.5 × 9.0 mm` | Glue-free quick-release cradle | Hook front edge under the 2 front corner lips, press down to click behind the 2 rear thumb-release latches. A printed right-side leaf spring absorbs ±1.5 mm length variance; corners leave dovetail nubs and MB102 end clear |
| **DFRobot GP8403 DAC** (`DFR0971`) | `27.0 × 30.0 mm` PCB (`35.5 mm` w/ terminal), 2 holes `20.0 mm` apart (Ø3.1 mm) | 2 split snap-posts on I2C end + 2 corner support/retainer clips on terminal end | I2C plug faces `+Y` toward Pi 4B GPIO; green 0–10 V terminal faces `-Y` toward breadboard; rear clips sit at `±11 mm` outside the `15.6 mm` terminal block |

## Cable reach verification

| Cable | Path / straight-line distance | Available length | Status |
|---|---|---|---|
| Camera A CSI ribbon → Pi 3B | `109.6 mm` smooth 2D arch (0° twist) | ~130 mm | OK (~20 mm slack) |
| Camera B CSI ribbon → Pi 4B | `109.6 mm` smooth 2D arch (0° twist) | ~130 mm | OK (~20 mm slack) |
| Galvo X motor → Galvo driver | `~30 mm` | ~190 mm | OK |
| Galvo Y motor → Galvo driver | `~74 mm` | ~200 mm | OK |
| Breadboard → Galvo driver (`X GND Y`) | `~42 mm` | ≥ 150 mm | OK |
| DAC 0–10 V → Breadboard | `~34 mm` | ≥ 150 mm | OK |
| Pi 4B GPIO → DAC Gravity I2C | `~104 mm` | ~250–300 mm | OK |
| PSU ±12 V → Galvo driver | `~121 mm` | ~220 mm | OK |
| PSU ±12 V → Breadboard | `~105 mm` | ≥ 150 mm | OK |
| Pi 3B GPIO ↔ Pi 4B GPIO (UART + sync) | `165 mm` (straight across center) | ~200 mm (standard 20 cm jumpers) | OK with 20 cm jumpers (note: a 15 cm jumper would be too short across the 165 mm stereo baseline) |

## Parts and slicing (Bambu Studio)

| File | Contents | Size | Volume |
|---|---|---|---|
| `platform_plate.3mf` | `platform` (ready to print flat on 256 × 256 bed) | `234.4 × 226.9 × 22.8 mm` | `82.2 cm³` |
| `test_plate.3mf` | `test_clips` + `test_footprints` (~20–25 min test print) | `115 × 37 mm` + `167 × 65 mm` | `24.2 cm³` |
| `stl/*.stl` | Individual STLs (`platform.stl`, `test_clips.stl`, `test_footprints.stl`) | | |

### Recommended workflow
1. **Print `test_plate.3mf` first** (~20 min, ~20 g filament):
   - **`test_clips`**: snap the short edge of a Pi onto the 49 mm pair, snap the GP8403 DAC onto the 20 mm pair, test one PSU M3 clip on a PSU corner, and check the feel of the galvo-driver clip (front) and breadboard thumb latch (back).
   - **`test_footprints`**: drop the PSU onto the 4 test pins and drop the galvo driver aluminum base into the test outline ring to confirm the photogrammetry measurements match your physical boards before committing to the full print.
   - If any dimension or clip tightness needs a tweak, open [llts_platform.scad](llts_platform.scad) in OpenSCAD (`Window > Customizer`), adjust the parameter (e.g., `psu_hole_dx`, `psu_hole_dy`, `drv_w`, `drv_d`, `pi_barb`, `psu_barb`), and re-run `./build.ps1` (Windows) or `./build.sh` (macOS/Linux).
2. **Print `platform_plate.3mf`**:
   - **Filament:** **PETG** is strongly recommended so the snap-fit PCB clips, breadboard thumb latches, and leaf spring flex cleanly over repeated insertions. (PLA also works because the clip relief slots extend 4.5 mm down into the standoffs, just press gently.)
   - **Process:** 0.20 mm Standard, **3 wall loops**, **15–20 % gyroid infill**, **supports OFF**, brim OFF (the open rails have large bed contact).
   - **Orientation:** already flat on `Z = 0` — do not Auto-orient.

## Assembly
1. Pull the two loose wedge feet (`foot_left`, `foot_right`) off the underside of the existing black head mount.
2. Press the head mount's 4 underside peg holes firmly down onto the platform's 4 tilted pegs.
3. Snap the **Pi 3B** (left) and **Pi 4B** (right) straight down onto their 4 corner clips (USB/Ethernet facing back). Connect both CSI ribbons straight up to the cameras.
4. Drop the **galvo driver** (black heatsink facing forward toward the galvo) straight down until both side clips click over its aluminum baseplate.
5. Snap the **±12 V PSU** onto its 4 back-left corner clips (230 V AC plug on the outer back-left edge) and route the mains wires through the left strain-relief guide. **Keep mains power unplugged while wiring.**
6. Hook the front edge of the **breadboard** under the two front lips and push the rear edge down until both rear thumb-latches click. (Push the thumb tabs back to detach anytime.)
7. Snap the **GP8403 DAC** onto its 2 front I2C-end clips and press the rear corners gently into the two rear retention tabs.

## Regenerating the files
- Windows PowerShell: `powershell -ExecutionPolicy Bypass -File cad/platform/build.ps1`
- macOS / Linux: `cd cad/platform && ./build.sh`
