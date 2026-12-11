# E46 330ci ESP32 bridge — Bill of Materials

Shift beeper with oil-temp variable redline, oil + coolant alerts, auto exhaust valve (315 MHz),
ELM327-over-Bluetooth for OBD apps, BLE live dashboard (web page), wireless firmware updates.
Reads the car's PT-CAN (500 kbps) in LISTEN-ONLY mode — never transmits on the car bus.

## Electronics
| Qty | Part | Notes |
|---|---|---|
| 1 | LilyGO T-CAN485 (ESP32, CAN + RS485 board) | Classic ESP32 (needed for Bluetooth Classic + BLE together) |
| 1 | NiceRF STX882 315 MHz ASK transmitter | Exhaust valve remote. DATA -> IO25, VCC 3.3 V (or 5 V for more range) |
| 1 | ~23.8 cm solid wire | 315 MHz quarter-wave antenna for the STX882, routed straight, away from metal |
| 1 | MH-FMD passive buzzer module (active-LOW, PNP) | I/O -> IO32, VCC 3.3 V. Loudest around 1800–2000 Hz |
| 1 | 12 V -> 5 V fixed mini buck converter | Powers the LilyGO from switched ignition 12 V |
| 1 | Inline fuse holder + 1 A fuse | Recommended on the 12 V feed |
| — | Wire, solder, heat-shrink, Kapton / foam tape | Solder everything — dupont jumpers shake loose in a car |

## Optional (RF TPMS, code included, not required)
| Qty | Part | Notes |
|---|---|---|
| 1 | CC1101 433 MHz module ("433M V2.0", 8-pin) | 3.3 V ONLY. SCK 18, MOSI 33, MISO 34, CSN 5, GDO0 35 |
| 1 | 10 µF + 100 nF capacitors | Across CC1101 VCC/GND at the module |
| 4 | 433.92 MHz TPMS sensors, BMW Gen5 / Schrader AG5SP4 format | Wheel IDs are set over serial (`iPF <ID>` etc.) |

## Car side
| Item | Notes |
|---|---|
| E46 PT-CAN tap (CAN-H / CAN-L) | 500 kbps. LilyGO CAN_RX IO26, CAN_TX IO27, CAN_SE IO23 LOW. Remove the board's 120 Ω terminator if fitted (the car bus is already terminated) |
| Switched ignition 12 V + chassis ground | Into the buck converter |
| Aftermarket exhaust valve with a 315 MHz remote | Capture your remote's OPEN/CLOSE codes first (rc-switch receive sketch) and put them in the code |

## Pin map (LilyGO T-CAN485)
| Pin | Use |
|---|---|
| IO26 / IO27 / IO23 | CAN RX / TX / transceiver enable (LOW) |
| IO25 | STX882 DATA |
| IO32 | Buzzer I/O |
| IO18 / IO33 / IO34 / IO5 / IO35 | CC1101 SCK / MOSI / MISO / CSN / GDO0 (optional) |
| IO16 | Board's 5 V booster enable — set HIGH, don't use for anything else |
| IO12 | Strapping pin — leave empty |

## Software
- Arduino IDE 2, ESP32 Arduino core 3.3.x, board "ESP32 Dev Module"
- Partition scheme: **Minimal SPIFFS (1.9 MB APP with OTA)** — needed for wireless updates
- Library: **rc-switch** (RCSwitch). Everything else is built into the ESP32 core
  (Preferences, BluetoothSerial, BLE, Update, SPI, TWAI)
- Before flashing: set your own `OTA_KEY` (in the .ino AND ota_flash.ps1) and your exhaust remote codes
- First flash over USB; after that, `ota_flash.ps1` updates it over Bluetooth (ignition on, engine off)

## Settings in this build
- Redline by oil temp: <40 °C 3500 | 40–45 4000 | 46–53 4500 | 54–63 5000 | 64–77 5500 | 78–94 6000 | ≥95 6500
- Shift beeps at redline −800 / −600 / −400 (1800 / 1850 / 1900 Hz), continuous tone from redline −150 (1950 Hz)
- Warm-up chime at 95 °C oil
- Oil: 115 °C ding-dong, 125 °C warble. Coolant: 105 °C ding-dong, 110 °C siren (repeats every 60 s)
- Exhaust: OPEN when rpm > 3700 for 3 s, CLOSE when rpm < 2500 for 3 s (or 3 s after CAN is lost)
