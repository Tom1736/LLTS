# Hardware und Zugang (Stand 2026-12-07)

## Geräte im WLAN (192.168.1.0/24)
| | Pi Zero W | Pi 3B | Pi 4B |
|---|---|---|---|
| IP | **192.168.1.48** | **192.168.1.94** | **192.168.1.88** (WLAN), 192.168.1.87 (LAN) |
| Hostname | `pizero` | `raspberry3b` | `raspberry4b` |
| MAC | b8:27:eb:43:13:ce | b8:27:eb:7a:1b:5e | WLAN 98:fe:54:22:6e:2a, LAN 98:fe:54:22:6e:29 |
| Modell | Raspberry Pi Zero W Rev 1.1: ARMv6, **1 Kern**, 426 MB RAM | Raspberry Pi 3 Model B Rev 1.2, 64-bit | Raspberry Pi 4 Model B Rev 1.5, 4 Kerne, 2 GB RAM |
| OS | Raspbian 13, Kernel 6.18.50+rpt-rpi-v6 | Debian 13, Kernel 6.18.50 | Debian 13, Kernel 6.18.65+rpt-rpi-v8 (neu installiert 2026-12-05) |
| libcamera / rpicam-apps | 0.7.2 / 1.13.0 | 0.7.2 / 1.14.0 | 0.8.0 / 1.15.0 |
| Benutzer | `tom` | `tom` | `tom` |
| Kamera | OV9281, Bild steht auf dem Kopf (Kamera um 180° gedreht montiert) | OV9281 | OV9281 (in `config.txt` eingetragen) |
| Rolle | Kamera-Knoten B | Kamera-Knoten A, bisher Hauptschleife | **Neuer Hauptknoten**, steuert seit 2026-11-30 den Galvo-DAC |
| Ergebnisse | [test-results-2026-11-02.md](test-reports/test-results-2026-11-02.md) | [test-results-2026-10-29.md](test-reports/test-results-2026-10-29.md) | [galvo-analog-stage.md](galvo-analog-stage.md#test-on-the-pi-4-2026-11-30) |

- **Die IPs kommen per DHCP und können sich ändern.** Am besten im Router fest reservieren.
- **Pi finden:** In der Geräteliste des Routers oder mit `arp -a` am PC. Pi Zero W und Pi 3B haben MAC-Adressen, die mit `b8-27-eb` beginnen, der Pi 4B mit `98-fe-54`.
- **Passwort:** nicht im Repo, im Team nachfragen. `sudo` geht auf dem Pi 3B und dem Pi 4B ohne Passwort (`/etc/sudoers.d/010-tom-nopasswd`), auf dem Zero verlangt es das Passwort.
- **Pi 4B im WLAN:** seit 2026-11-30 im Router-WLAN (5 GHz, Kanal 52), eingerichtet mit NetworkManager (`nmcli`), verbindet sich nach einem Neustart selbst. Das LAN-Kabel ist nicht mehr nötig; ohne Kabel ist der Pi nur unter .88 erreichbar.

## Verbinden
```
ssh tom@192.168.1.48        # Zero
ssh tom@192.168.1.94        # 3B
ssh tom@192.168.1.88        # 4B (WLAN)
```
**SSH-Schlüssel hinterlegen**, einmalig pro Pi (danach kein Passwort mehr nötig). Für die Windows-Eingabeaufforderung:
```
type %USERPROFILE%\.ssh\id_ed25519.pub | ssh tom@<ip> "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
```
Stand 2026-11-03 ist auf beiden Pis ein Schlüssel vom Mac hinterlegt (SSH-Aliase `pi3` und `pizero`). Seit 2026-11-30 auch auf dem Pi 4B (Schlüssel `~/.ssh/pi4`, Alias `pi4`, zeigt seit 2026-12-07 auf die WLAN-Adresse .88).

## Kamera-Konfiguration

CAM: https://www.bastelgarage.ch/1mp-ov9281-global-shutter-camera-79-fov-for-raspberry-pi-4b-5?search=OV9281

Die OV9281 wird **nicht automatisch erkannt**: `camera_auto_detect=1` gilt nur für offizielle Raspberry-Pi-Kameras. Auf beiden Pis steht deshalb in `/boot/firmware/config.txt`:
```
camera_auto_detect=0
dtparam=i2c_vc_baudrate=400000
dtoverlay=ov9281
```
Danach ist ein Neustart nötig. Prüfen mit `rpicam-hello --list-cameras`. Erwartet wird: `ov9281 [1280x800 10-bit MONO] (/base/soc/i2c0mux/i2c@1/ov9281@60)`.
Auf beiden Pis liegt eine Sicherung der vorherigen Datei als `config.txt.bak-2026-11-02`. Auf dem Zero ist es der Stand vor den Kamera-Einträgen, auf dem 3B der Stand vor der Umstellung auf I2C mit 400 kHz.
**I2C mit 400 kHz ist nötig**, damit das ROI ohne Drops verschoben werden kann (siehe [crop-evaluation.md](test-reports/crop-evaluation.md)).

**Pi 3B, DAC-Test (2026-11-16):** Zusätzlich `dtparam=i2c_arm_baudrate=400000` direkt unter `dtparam=i2c_arm=on` (Header-I2C, GPIO2/3, `/dev/i2c-1`), Sicherung als `config.txt.bak-2026-11-16`. Der GP8403-DAC antwortet auf Adresse 0x5F, Test: [tools/dac/dac_test.py](../tools/dac/dac_test.py), Latenz-Marker auf GPIO 27 (Pin 13).

## Pi 4B: Galvo-DAC (2026-11-30)
Seit 2026-11-30 hängt der GP8403-DAC am Pi 4B statt am Pi 3B.

**`config.txt`:** `dtparam=i2c_arm=on` und `dtparam=i2c_arm_baudrate=400000` (Header-I2C, GPIO2/3, `/dev/i2c-1`, 400 kHz), dazu `i2c-dev` in `/etc/modules` und das Paket `i2c-tools`. Sicherung der vorherigen Datei als `config.txt.bak-2026-11-30`. Prüfen mit `/usr/sbin/i2cdetect -y 1` (liegt nicht im `PATH` von `tom`): Der DAC antwortet auf **0x5F**.

**Verkabelung** (Gravity-DAC → Pi-4B-Header, gleiche Pins wie am 3B):
| DAC | Pi 4B | Warum |
|---|---|---|
| + (VCC) | Pin 1 (3,3 V) | Die Pull-ups des Moduls hängen an VCC. Mit 5 V lägen 5 V an GPIO2/3, die nur 3,3 V vertragen. |
| − (GND) | Pin 6 (GND) | Einzige Masseverbindung des Pi zur Analogstufe |
| D (SDA) | Pin 3 (GPIO2) | |
| C (SCL) | Pin 5 (GPIO3) | |

- **Masse sternförmig:** DAC-GND geht auf den gemeinsamen Massepunkt der Analogstufe ([galvo-analog-stage.md](galvo-analog-stage.md)). Keine zweite Masseleitung vom Pi zum Breadboard oder zu den Galvo-Treibern, sonst entsteht eine Masseschleife, und der Galvostrom landet als Störung auf X/Y.
- **Kurze Leitungen** (unter ca. 20 cm), SDA und SCL jeweils neben einer Masseleitung oder verdrillt, weg von den Versorgungsleitungen der Galvo-Treiber.
- **Pi-Netzteil:** eigenes 5-V/3-A-USB-C-Netzteil, nie aus der ±12-V-Versorgung oder dem MB102.
- **Header-I2C und Kamera-I2C sind getrennte Busse** (die Kamera nutzt den Bus im CSI-Anschluss). ROI-Schreibzugriffe und DAC-Schreibzugriffe warten also nicht aufeinander.
- Der Scope-Marker auf GPIO 27 (Pin 13) läuft auch auf dem Pi 4B: Der BCM2711 hat dieselben GPIO-Register (GPFSEL, GPSET0, GPCLR0) wie der BCM2837.
- **Laser schalten (seit 2026-12-10): GPIO 26 (Pin 37).** Der Laser hängt an 5 V und wird über einen Transistor geschaltet, die Basis geht über 2 kΩ an GPIO 26. GPIO high = Laser an. Für [galvo_text.py](../tools/dac/galvo_text.py): `--laser-gpio 26`.
- **Frei halten:** Pin 11/12 (GPIO17/18, Frame-Sync), GPIO14/15 (UART vom Zero), GPIO7-11 (SPI0, für einen späteren SPI-DAC mit LDAC).
- **Skripte** liegen auf dem Pi 4B unter `~/llts/tools/dac` (Kopie von [tools/dac](../tools/dac/)).
- **Kanäle:** Kanal 0 = X, Kanal 1 = Y. Bis 2026-11-30 war das am Aufbau vertauscht (Kanal 0 bewegte Y), die Leitungen wurden umgesteckt.

Modi (beide Pis gleich):
| Format | 640x400 | 1280x720 | 1280x800 |
|---|---|---|---|
| R8 | 309,79 fps | 171,79 fps | 143,66 fps |
| R10 | 247,83 fps | 137,42 fps | 114,93 fps |

Die libcamera-Angaben für R8 sind ca. 4 % zu hoch, siehe die Messungen in [test-results-2026-10-29.md](test-reports/test-results-2026-10-29.md).
- 640x400 tastet das volle Sensorbild 2× ab (laut crop-evaluation Skipping, y_inc 2).
- Höhere Bildraten bekommt man per **Sensor-Crop (ROI)** über I2C, bis über 1000 fps (siehe [crop-evaluation.md](test-reports/crop-evaluation.md)).
- Der Treiber streamt mit **Mirror und Flip** (Register 0x3820/0x3821). Bildkoordinaten (Ausgabe-Pixel) und Sensor-Array-Koordinaten sind also gespiegelt; `tools/crop/roi.py` rechnet das um.

## Verbindung Pi 3B ↔ Pi 4B (gemessen 2026-12-01)
**Der Pi 4B gibt den Takt vor.** Er erzeugt auf GPIO18 einen 10-Hz-PWM-Takt, beide Pis lesen ihn auf GPIO17 ein und regeln ihre Kamera darauf (siehe [tools/sync/README.md](../tools/sync/README.md)). Gemessen mit einem Pull-up/Pull-down-Test (alle Pins bleiben Eingänge):

| Pi 3B | Pi 4B | Wozu |
|---|---|---|
| – | Pin 12 (GPIO18, PWM) ↔ Pin 11 (GPIO17), Brücke | Der 4B stempelt seinen eigenen Takt |
| Pin 11 (GPIO17) | Pin 11/12 (GPIO17/18) | Takt zum 3B |
| Pin 8 (GPIO14, TX) | Pin 10 (GPIO15, RX) | UART, gekreuzt |
| Pin 10 (GPIO15, RX) | Pin 8 (GPIO14, TX) | UART, gekreuzt |
| Pin 6 (GND) | GND | Gemeinsame Masse der beiden Pis |

- Der GPIO18 des 3B ist nicht verdrahtet.
- **Takt starten** (nach jedem Neustart, braucht `sudo`): `ssh -t pi4 "sudo ~/llts/tools/sync/pulse.sh"`. `camsync` läuft auf beiden Pis ohne `sudo` (Benutzer `tom` ist in der Gruppe `gpio`).
- **Test 2026-12-01:** `camsync -t 12` gleichzeitig auf beiden Pis: beide LOCKED, 120 von 120 Flanken, Phasenfehler +3,6 ± 2,3 µs (3B) und +3,1 ± 2,8 µs (4B), max. 10,5 µs, 0 Drops.
- **UART:** seit 2026-12-07 auf beiden Pis aktiv (`enable_uart=1`, `dtoverlay=disable-bt`, keine Konsole auf `serial0`): `/dev/serial0` → `ttyAMA0` (PL011). Getestet mit 115200 Baud in beide Richtungen (siehe unten).
- Frei gehalten: GPIO7-11 (SPI0, für einen späteren SPI-DAC).

Vorher (mit dem Pi Zero) gab der Pi 3 den Takt vor: Pi 3 Pin 12 → Pi 3 Pin 11 (Brücke) und → Zero Pin 11, GND Pin 14 ↔ Pin 14.

## Pi 4B neu installiert (2026-12-05) und neu eingerichtet (2026-12-07)
Die SD-Karte des Pi 4B wurde am 2026-12-05 neu bespielt (Debian 13 trixie, gleiche Hardware, gleiche MAC). Am 2026-12-07 gefunden:
- `config.txt` im Auslieferungszustand: `#dtparam=i2c_arm=on` auskommentiert (kein `/dev/i2c-1`, DAC nicht erreichbar), `camera_auto_detect=1` ohne `dtoverlay=ov9281` (`rpicam-hello`: „No cameras available!“), kein UART.
- `cmdline.txt` enthielt `console=serial0,115200`: Eine Login-Konsole hätte auf dem UART gelegen.
- `sudo` verlangte ein Passwort, `~/llts` (Skripte, `camsync`, `aimcam`) fehlte.
- Der SSH-Schlüssel vom Mac war noch hinterlegt (vom Imager), der Alias `pi4` zeigte auf die alte LAN-Adresse .87.

**Neu einrichten** mit [tools/setup/pi_setup.sh](../tools/setup/pi_setup.sh). Das Skript übernimmt den Stand des Pi 3B: sudo ohne Passwort, Header-I2C und Kamera-I2C mit 400 kHz, `camera_auto_detect=0` und `dtoverlay=ov9281`, `enable_uart=1` und `dtoverlay=disable-bt`, keine Konsole auf `serial0`, `i2c-dev` beim Start, `i2c-tools`. Es sichert `config.txt` und `cmdline.txt` als `*.bak-<Datum>` und kann mehrfach laufen. Braucht einmal das Passwort:
```
scp tools/setup/pi_setup.sh pi4:/tmp/ && ssh -t pi4 sudo sh /tmp/pi_setup.sh
ssh pi4 sudo reboot
```
Noch offen: `~/llts/tools` wieder auf den Pi 4B kopieren und `camsync`/`aimcam` dort bauen.

**Tests 2026-12-07** (alle bestanden):
| Was | Wie | Ergebnis |
|---|---|---|
| Takt-Leitung | 4B GPIO18 per libgpiod auf 1/0 gesetzt, GPIO17 auf beiden Pis mit Gegen-Pull gelesen (vor dem Setup, ohne `sudo`) | 4B und 3B folgen beide |
| DAC-Leitungen | I2C per Software auf GPIO2/3 (nur Adressbyte, Galvo bewegt sich nicht), vor dem Setup | Nur 0x5F antwortet |
| UART 3B TX → 4B RX, Ruhepegel | 4B GPIO15 mit Pull-down gelesen | 1 (TX des 3B liegt an) |
| sudo | `sudo -n true` | ohne Passwort |
| I2C | `sudo i2cdetect -y 1` | 0x5F |
| Kamera | `rpicam-hello --list-cameras` | `ov9281 [1280x800 10-bit MONO]` |
| UART | `stty -F /dev/serial0 115200 raw -echo`, eine Zeile senden, auf der Gegenseite `cat` | 4B → 3B und 3B → 4B kommen an |

Nicht getestet: der Scope-Marker auf GPIO27 (braucht das Oszilloskop), Galvo-Bewegung, `camsync` mit dem echten Takt.

## Galvo-Spiegel
- **Bestellt:** ZJ15K Galvo-Scanner, [AliExpress 1005010190669822](https://de.aliexpress.com/item/1005010190669822.html)

| | Laut Händler |
|---|---|
| Modell | ZJ15K. Titel: „15 kHz SLA 3D 400–700 nm 450 nm Laser-Galvo-Scanner 15 kpps Scannen Galvanometer Galvo-Spiegel DIY Animation Bühnenlicht“ |
| Geschwindigkeit | bis 15 kpps |
| Wellenlänge | 400–700 nm (sichtbarer Bereich), im Text zusätzlich 450 nm genannt. Prüfen, ob unser Laser in diesem Bereich liegt. |
| Versorgung | 12 V DC |
| Steuerung | „DMX-kompatibel“, eher Werbetext. Galvo-Treiber nehmen normalerweise ein analoges X/Y-Signal. |
| Paket | 13 × 8 × 9 cm, 0,400 kg |
| Zertifizierung | CE |

- **Noch unbekannt:** Erst am Gerät bzw. am Treiber ablesen oder messen.
  - Scanwinkel
  - Eingangssignal: Spannungsbereich (oft ±5 V oder ±10 V), differentiell oder single-ended
  - Treiberplatine dabei? Wie sieht die 12-V-Versorgung genau aus (Händler schreibt „integriertes Netzteil“)?
  - Einschwingzeit / Step-Response
  - Spiegelgröße / Apertur
  - Max. Laserleistung
  - Anschlussbelegung
- Davon hängen DAC und Verstärker ab: Spannungsbereich, differentiell oder nicht. Die Einschwingzeit geht in die Vorhaltezeit des Prädiktors ein (siehe [system-architecture.md](system-architecture.md)).

## Wichtig
- ⚠️ **Das Kamerakabel nie unter Strom ab- oder anstecken.** Danach liefert der Sensor nichts mehr (`stream on failed in subdev`, `Device timeout`). Nur ein Neustart hilft, und das Abstecken kann die Hardware beschädigen.
- **Zero W:**
  - **Nur 2,4-GHz-WLAN** (der Pi 4B ist im 5-GHz-Netz).
  - **Kleiner 22-poliger Kameraanschluss**, braucht ein Adapterkabel von 22 auf 15 Pins.
  - Nur 1 langsamer Kern. Das Livebild in 1280x800 lastet ihn zu ca. 100 % aus.
  - Als Kamera-Knoten B (Test 8, [Ergebnisse](test-reports/test-results-2026-11-02-test8.md)): Die Aufnahme schafft dieselben Bildraten wie der 3B, ohne Drops. Mit einem ROI bis 320 px Breite kommt er auch bei 678–1721 fps mit. Bei voller Breite und bei 640x400 mit Detektion (max. ~150 fps) ist die CPU zu langsam.
  - ⚠️ Eine SCHED_FIFO-Schleife, die nicht hinterherkommt, legt den Zero komplett lahm, auch SSH. Timeouts deshalb mit höherer Priorität starten, siehe `tools/bench/test8.sh`.
- **Pi 3B:** Es wird noch **Unterspannung** geloggt, das Netzteil muss geprüft werden (crop-evaluation, Next steps).
- **Der Treiber schaltet den Sensor aus, wenn nicht gestreamt wird.** Register sind erst nach STREAMON erreichbar, und jedes STREAMON schreibt den Modus neu. Ein ROI muss deshalb nach jedem Start neu gesetzt werden.
- **Livebild / Fokus / Kalibrierung:** `tools/calib/live.py` auf dem Pi starten und `http://<ip>:8000` öffnen. Anleitung: [tools/calib/README.md](../tools/calib/README.md). Auf dem Zero liegt es auch unter `~/t/live.py`.
- **PowerShell und SSH:** Mehrzeilige Befehle aus PowerShell kommen mit BOM und CRLF beim Pi an, und bash versteht sie dann nicht. Besser Git Bash oder die Windows-Eingabeaufforderung verwenden.
