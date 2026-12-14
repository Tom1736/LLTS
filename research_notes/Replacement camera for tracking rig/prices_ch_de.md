# Replacement camera for tracking rig: prices and availability in Swiss and German shops (checked 2026-12-08)

Conversion rate used: 1 EUR = 0.94 CHF (the rate given in the brief, not checked against a live rate). USD and GBP prices are shown as listed and not converted reliably. As a rough guide only, USD 1 ≈ CHF 0.80 and GBP 1 ≈ CHF 1.07 (assumed, not checked).
All prices include VAT unless marked otherwise. "Seen" means the date of this check, 2026-12-08. Most prices come from fetching the product or category page. Prices that come only from search snippets are marked (snippet).

## Q1: Cheapest reliable source for each candidate (price and stock)

### Takeaway
The only true colour global-shutter CSI camera that is officially supported on a stock Pi and that Swiss or German shops actually list is the **Raspberry Pi Global Shutter Camera (IMX296)**. It costs 58.90 EUR at BerryBase and CHF 64.90 at Bastelgarage, is **out of stock at both**, and needs a lens. With the official 6 mm CS lens (28.90 EUR, in stock at BerryBase) the total is about **CHF 83–93**.
No Raspberry Pi CSI version of the OV9782 turned up in any CH or DE shop. The OV9782 modules on sale are built for Luxonis DepthAI/OAK boards or are USB cameras.
The mono OV9281 baseline costs **CHF 28.90 at Bastelgarage**, but the stock status there is contradictory.

### Price / availability table

| Candidate | Shop | Price | ≈ CHF | Stock (2026-12-08) | Notes | URL |
|---|---|---|---|---|---|---|
| **OV9281 mono GS 1 MP, 79° (DFRobot SEN0634)**, the baseline | bastelgarage.ch | CHF 28.90 | 28.90 | **Contradictory**: banner says "Out of stock!", details say "In Stock" | Ships with **both a 15-15 pin and a 15-22 pin FPC cable** | [Bastelgarage](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5) |
| OV9281 mono (same DFRobot SKU) | digitec.ch | listed, price not retrieved | – | – | The page exists, but digitec timed out | [digitec](https://www.digitec.ch/en/s1/product/dfrobot-1mp-ov9281-global-shutter-kamera-79-fov-fuer-raspberry-pi-4b5-development-boards-kits-54793104) |
| OV9281 mono (Waveshare OV9281-120) | waveshare.com (EUR store) | ≈ 27 EUR (snippet) | ≈ 25 | – | Supports Pi 5/4B/3B+/3A+/Zero | [Waveshare](https://www.waveshare.com/directory/currency/switch/currency/EUR/uenc/aHR0cHM6Ly93d3cud2F2ZXNoYXJlLmNvbS9wcm9kdWN0L3Jhc3BiZXJyeS1waS9vdjkyODEtMTIwLWNhbWVyYS5odG0,/) |
| **Raspberry Pi Global Shutter Camera (IMX296 colour, C/CS)** | berrybase.de | 58.90 EUR | 55.37 | **Not available** ("Artikel aktuell nicht lieferbar") | No lens. Includes C-CS adapter, screwdriver and 150 mm ribbon cable. Listed for Pi 4B/3B+/3B/3A+ | [BerryBase](https://www.berrybase.de/raspberry-pi-global-shutter-kamera) |
| same | bastelgarage.ch | CHF 64.90 | 64.90 | **Out of stock** | No lens. 150 mm ribbon cable. Bastelgarage does not list the 6 mm CS lens | [Bastelgarage](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount) |
| same | buyzero.de | 59.00 EUR (snippet) | 55.46 | unknown | | [buyzero](https://buyzero.de/a/s/products/raspberry-pi-global-shutter-camera) |
| same | elektor.com | 59.95 EUR (snippet) | 56.35 | unknown | | [Elektor](https://www.elektor.com/raspberry-pi-global-shutter-camera) |
| same | pimoroni (EU) | 50.95 EUR (snippet) | 47.89 | **Out of stock** (snippet) | | [Pimoroni](https://shop.pimoroni.com/en-eu/products/raspberry-pi-global-shutter-camera) |
| same | de.farnell.com | 43.28 EUR **excl. VAT** (snippet) | 40.68 net | unknown | Business distributor | [Farnell DE](https://de.farnell.com/raspberry-pi/sc0926/kamera-global-shutter-computer/dp/4163984) |
| same | digitec/galaxus.ch | price not retrieved | – | – | The snippet says it is sold by a third-party seller | [digitec](https://www.digitec.ch/en/s1/product/raspberry-pi-global-shutter-camera-camera-electronics-modules-24646382) |
| 6 mm wide-angle lens, CS-mount (official, CLENS-6WW) | berrybase.de | 28.90 EUR | 27.17 | **In stock** (53), 1–3 days | The cheapest lens for the GS camera | [BerryBase](https://www.berrybase.de/raspberry-pi-global-shutter-kamera) |
| 16 mm telephoto lens, C-mount (official) | berrybase.de | 59.90 EUR | 56.31 | In stock (48) | | same page |
| CS lenses | bastelgarage.ch | 25 mm CHF 45.90 · 8–50 mm zoom CHF 47.90 · 16 mm CHF 59.90 | | | No 6 mm lens listed | [Bastelgarage](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount) |
| Waveshare IMX296 Global Camera (A) (colour GS) | waveshare.com | USD 62.99 (snippet) | ≈ 50 | unknown | Not found in any CH/DE shop | [Waveshare](https://www.waveshare.com/product/ai/cameras/imx296-global-camera-a.htm) |
| **OV9782 colour GS**: Arducam B0421, **for DepthAI OAK, not Pi CSI** | welectron.com | 41.90 EUR (snippet) | 39.39 | unknown | For the OAK-D W / OAK FFC boards. **No Pi CSI driver or connector** | [welectron](https://welectron.com/Arducam-B0421-OV9782-Global-Shutter-Color-1MP-Wide-Angle-Camera-Module-for-DepthAI-OAK) |
| OV9782: Arducam B0335 22-pin for DepthAI | welectron.com / arducam.com | USD 59.99 at Arducam (snippet) | | | For OAK DM1090FFC, not Pi | [welectron](https://welectron.com/Arducam-B0335-for-DepthAI-DM1090FFC-1MP-OV9782-Global-shutter-color-MIPI-camera-module-22pin), [Arducam](https://www.arducam.com/product/arducam-1mp-ov9782-global-shutter-color-mipi-camera-module-22pin-for-depthai-oak-dm1090ffc) |
| OV9782 USB UVC board (Arducam B0385, 100–120 fps) | newegg | USD 89.99–99.99 (snippet) | | | USB 2.0, not CSI. It does work on a Pi | [Arducam](https://www.arducam.com/product/100fps-global-shutter-color-usb-camera-board-1mp-ov9782-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi-arducam/), [Newegg](https://www.newegg.com/arducam-b0385-usb/p/1EF-022M-00058) |
| **Arducam AR0234 colour GS 2.3 MP Pivariety (B0353)** | thepihut.com (UK) | GBP 105.60 (snippet; VAT status unclear) | ≈ 113 | 2 in stock (snippet) | Ships with 15-22 pin and 22-22 pin cables. libcamera only | [The Pi Hut](https://thepihut.com/products/arducam-pivariety-ar0234-full-hd-colour-global-shutter-camera-for-raspberry-pi) |
| TechNexion AR0234 with RPi 15/22-pin adapter | technexion.com | USD 117.95 (snippet) | ≈ 94 | unknown | | [TechNexion](https://technexion.com/shop/embedded-vision/mipi-csi2/evk/tevs-ar0234-c-s32-ir-rpi15/) |
| **Camera Module 3 (IMX708) standard** | berrybase.de | 28.90 EUR | 27.17 | **Not available** | | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |
| same | bastelgarage.ch | CHF 29.90 | 29.90 | Stock not checked (shown in related items) | | [Bastelgarage (related list)](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount) |
| same | getgoods.com | CHF 27.25 (snippet) | 27.25 | 3–4 days delivery (snippet) | | [getgoods](https://www.getgoods.com/products/4651549/Raspberry-Pi-SC1223-Camera-Module-3-CMOS-colour-camera-unit-Compatible-with-development-kits-Raspberry-Pi.html) |
| same | ch.farnell.com | CHF 20.03 (snippet, probably excl. VAT) | | unknown | Business distributor | [Farnell CH](https://ch.farnell.com/en-CH/c/raspberry-pi/raspberry-pi-peripherals-accessories/raspberry-pi-cameras-lenses) |
| same | digitec.ch | price not retrieved | | | | [digitec](https://www.digitec.ch/en/s1/product/raspberry-pi-camera-module-3-standard-75-camera-electronics-modules-24041965) |
| Camera Module 3 **Wide** | berrybase.de | 39.90 EUR | 37.51 | **Not available** | | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |
| Camera Module 3 Wide | ch.farnell.com | CHF 19.88 (snippet, probably excl. VAT) | | unknown | | [Farnell CH](https://ch.farnell.com/en-CH/c/raspberry-pi/raspberry-pi-peripherals-accessories/raspberry-pi-cameras-lenses) |
| Camera Module 3 NoIR | berrybase.de | 28.90 EUR | 27.17 | **In stock** (35) | No IR filter, so colours look off under daylight or tungsten light | same |
| Camera Module 3 NoIR | bastelgarage.ch | CHF 34.90 | | not checked | | [Bastelgarage](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount) |
| Camera Module 3 Wide NoIR | berrybase.de | 36.50 EUR | 34.31 | **In stock** (100+) | | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |
| **Camera Module v2 (IMX219)** | berrybase.de | 16.90 EUR | 15.89 | **Not available** | | same |
| Camera Module v2 NoIR | berrybase.de | 16.90 EUR | 15.89 | In stock (100+) | | same |
| IMX219 8 MP clones (79.3° / 120° / 4-lane 120°) "for Pi 5" | bastelgarage.ch | CHF 26.90 / 28.90 / 25.90 | | not checked | "For Pi 5", so they may ship only with a 22-pin cable; check before ordering | [Bastelgarage (related list)](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5) |
| Waveshare adjustable-focus camera (RPI-CAM-B; Waveshare "Camera (B)" is OV5647, not stated on the BerryBase page) | berrybase.de | 14.90 EUR | 14.01 | In stock (90) | | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |
| Mini camera module (RPI-CAM-SH) | berrybase.de | 9.90 EUR | 9.31 | In stock (100) | Sensor not stated | same |
| 5MP camera (RPI-CAM-A) | berrybase.de | 5.90 EUR | 5.55 | Not available | Probably OV5647 | same |
| **Arducam IMX462 2 MP colour STARVIS, M12 141° lens** | arducam.com | USD 39.99 (snippet) | ≈ 32 + shipping | unknown | Supports Pi 3/4/5/Zero. Up to 60 fps at 1080p per Arducam (Newegg says 30 fps) | [Arducam](https://www.arducam.com/?p=95410) |
| Arducam IMX462 motorized IR-cut | arducam.com | USD 59.99 (snippet) | | | | [Arducam](https://www.arducam.com/?p=92268) |
| **Raspberry Pi HQ Camera (IMX477)** | berrybase.de | 59.90 EUR | 56.31 | **Not available** | No lens | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |
| HQ Camera, M12 mount | berrybase.de | 51.90 EUR | 48.79 | Not available | | same |
| HQ Camera CS | bastelgarage.ch | CHF 60.90 | | not checked | | [Bastelgarage](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount) |
| Raspberry Pi AI Camera (IMX500) | berrybase.de / bastelgarage.ch | 77.90 EUR (in stock, 67) / CHF 79.90 | 73.23 | | | same pages |
| M12 lenses (for M12-mount modules) | berrybase.de | 2.7 mm 28.90 EUR, 8 mm 28.90 EUR, 25 mm 16.90 EUR | | In stock | | [BerryBase cameras](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/) |

### Shipping
- **Bastelgarage (CH):** under CHF 80, PostPac Economy costs CHF 6.90 (delivered two working days later) and PostPac Priority CHF 8.90 (next working day). From CHF 80, shipping is free. Orders paid by 15:00 usually ship the same day, and free pickup is possible in Subingen. Shipping to Germany or the EU is "only on request". — [Bastelgarage Versandkosten](https://www.bastelgarage.ch/versandkosten)
- **BerryBase (DE):** free shipping from 200 EUR. Below that, the amount is not shown on the product page. Items in stock ship in 1–3 days. — [BerryBase](https://www.berrybase.de/raspberry-pi-global-shutter-kamera)

### Inferences
- The cheapest Pi-native colour global-shutter option is the official GS camera plus the 6 mm lens, both from BerryBase: 58.90 + 28.90 = **87.80 EUR ≈ CHF 82.50** plus shipping. **The camera is currently out of stock there.** From Bastelgarage the camera is CHF 64.90 (also out of stock) and the lens would have to come from elsewhere, so about CHF 92 or more.
- The OV9782 is not a practical Pi CSI option. The only OV9782 boards on sale are OAK/DepthAI modules, which use the wrong connector and have no libcamera driver, or USB UVC boards at about USD 90–100. Arducam's global-shutter overview page does mention an "OV9281/OV9782" pair, but no Pi CSI OV9782 listing turned up ([Arducam GS overview](https://www.arducam.com/global-shutter-camera-for-raspberry-pi/)).
- Several key items are out of stock at BerryBase today: GS camera, CM3 standard, CM3 Wide, v2, HQ. The NoIR variants are in stock.

### Gaps
- Not checked, because of the tool-call budget: pi-shop.ch (the search returned nothing from it), brack.ch, conrad.ch, reichelt.de, botland, eckstein-shop.de, semaf.at, rasppishop.de, Amazon.de and AliExpress. Also not checked: Innomaker IMX462/IMX290/IMX327 modules, Arducam IMX519, and Arducam IMX290/IMX327 modules. No prices for these.
- Digitec/Galaxus prices were not retrieved because the site timed out. The Arducam product page returned 403 and The Pi Hut returned 429, so their prices are snippet-only.
- Frame-rate specs for each candidate were not checked in this session, apart from the IMX462 claim above.
- The Bastelgarage OV9281 stock status is contradictory and needs a manual check.

## Q2: Which candidates fit under CHF 50 total, and which are just above

### Takeaway
No colour **global-shutter** Pi CSI camera fits under CHF 50 including a lens. Under CHF 50 you get either the **mono OV9281** again (CHF 28.90 + CHF 6.90 shipping = CHF 35.80 at Bastelgarage) or a **colour rolling-shutter** camera: CM3 at about CHF 27–30, v2/IMX219 at about CHF 16–29, OV5647 at about CHF 6–14, or the Arducam IMX462 at about USD 40 plus shipping and possible import costs.

### Cited Findings
- Under 50 CHF: OV9281 mono at CHF 28.90 ([Bastelgarage](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5)). CM3 at CHF 29.90 ([Bastelgarage](https://www.bastelgarage.ch/raspberry-pi-global-shutter-camera-cs-mount)) or 28.90 EUR, out of stock ([BerryBase](https://www.berrybase.de/raspberry-pi/raspberry-pi-computer/kameras/)). CM3 Wide at 39.90 EUR, out of stock (same). IMX219 clones at CHF 25.90–28.90 ([Bastelgarage](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5)). Arducam IMX462 at USD 39.99 ([Arducam](https://www.arducam.com/?p=95410)).
- Close to the limit:
  - Pimoroni lists the GS camera body alone at 50.95 EUR (≈ CHF 47.90), but out of stock and without a lens ([Pimoroni](https://shop.pimoroni.com/en-eu/products/raspberry-pi-global-shutter-camera)).
  - Waveshare lists the IMX296 Global Camera (A) at USD 62.99 ([Waveshare](https://www.waveshare.com/product/ai/cameras/imx296-global-camera-a.htm)).

### Inferences
- **CHF 50–100 tier:**
  - Official GS camera + 6 mm lens, about CHF 83–93. This is the only Pi-native colour global-shutter option.
  - HQ camera + 6 mm lens: 59.90 + 28.90 EUR ≈ CHF 83.50 (rolling shutter, but a bigger sensor).
  - AI camera, CHF 73–80.
- **CHF 100–200 tier:** Arducam AR0234 colour global shutter, about GBP 106 / USD 118 ([The Pi Hut](https://thepihut.com/products/arducam-pivariety-ar0234-full-hd-colour-global-shutter-camera-for-raspberry-pi), [TechNexion](https://technexion.com/shop/embedded-vision/mipi-csi2/evk/tevs-ar0234-c-s32-ir-rpi15/)). Arducam's AR0234 stereo kit is USD 259.99 and needs the Camarray HAT ([Arducam](https://www.arducam.com/?p=101194)).
- **Swiss import, general knowledge, not verified in this session:** Swiss customs waives import VAT when the tax due is under CHF 5. At the 8.1 % standard rate, that means consignments up to about CHF 62 in value including shipping pass without VAT. Couriers may still charge a handling fee. Orders from Arducam, AliExpress or The Pi Hut above that value will add VAT plus a courier fee.

### Gaps
- Exact Swiss duty and courier fees for Arducam, The Pi Hut and AliExpress were not checked.

## Q3: Bundles and cable compatibility with Pi 3B/4B

### Takeaway
The Pi 3B and 4B use the 15-pin "standard" CSI connector. Check that a "for Pi 5" module includes a 15-15 pin cable. The OV9281 from Bastelgarage and the Arducam AR0234 both ship with a 15-pin cable option. The official GS camera ships with a 150 mm cable and is explicitly listed for Pi 4B/3B+/3B. No GS camera + lens bundle was found in the shops checked.

### Cited Findings
- **DFRobot OV9281** includes a 15-15 pin FPC cable and a 15-22 pin FPC cable — [Bastelgarage](https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5)
- **Official GS camera:**
  - It ships with a 150 mm ribbon cable, a C-CS adapter and a screwdriver, but no lens. Compatibility is listed as Pi 4B, 3B+, 3B and 3A+ — [BerryBase](https://www.berrybase.de/raspberry-pi-global-shutter-kamera)
  - It stays in production until at least January 2032 — [Raspberry Pi](https://www.raspberrypi.com/products/raspberry-pi-global-shutter-camera/)
- **Arducam AR0234 B0353** includes a 15-22 pin cable and a 22-22 pin cable. It works on any Pi with a camera connector and supports libcamera only — [The Pi Hut (snippet)](https://thepihut.com/products/arducam-pivariety-ar0234-full-hd-colour-global-shutter-camera-for-raspberry-pi), [Arducam docs](https://docs.arducam.com:443/Raspberry-Pi-Camera/Pivariety-Camera/AR0234/)
- **Spare cables** at BerryBase: standard-to-mini camera cables at 1.20 / 2.30 / 3.50 EUR (200 / 300 / 500 mm), and Zero flex cables from 2.20 EUR — [BerryBase](https://www.berrybase.de/raspberry-pi-global-shutter-kamera)

### Inferences
- Pi 5 cameras usually ship with a 22-15 pin cable, which also suits a Pi 4B because the camera end is 15-pin. If a module has a 22-pin connector on the camera side, a Pi 4B needs a 22-15 pin cable (about 1–4 EUR).
- There is no bundle discount for the GS camera and lens, so price them separately. BerryBase is the only shop checked that has the official 6 mm lens in stock.

### Gaps
- Cable contents of the Bastelgarage IMX219 "for Pi 5" clones were not checked.
