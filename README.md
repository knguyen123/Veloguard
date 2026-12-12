# VeloGuard

Rear-facing bicycle radar with a helmet haptic alert system. Two battery-powered units talk to each other over Bluetooth Low Energy, with a wired serial fallback:

| Unit | Sketch | What it does |
|---|---|---|
| **Seat post** | `VeloGuard_SeatPost/` | Runs a K-MD7 radar, tracks vehicles approaching from behind, sends `L` / `R` / `B` alerts and a heartbeat to the helmet. Also drives the rear lights (tail, brake, turn signals, hazards) from the handlebar controls and flashes hazards after a crash. |
| **Helmet** | `VeloGuard_Helmet/` | Receives alerts and plays haptic patterns on left and right DRV2605L motor drivers. Reports link loss and low battery. |

Both units are built around an **Arduino Nano ESP32** and share the same battery, charging, button, status LED and deep-sleep design.

```
Veloguard-main/
├── LICENSE                         MIT
├── VeloGuard_Helmet/               Helmet firmware (Arduino sketch)
│   ├── VeloGuard_Helmet.ino
│   ├── config.h  pins.h            Flags, thresholds, GPIO map
│   └── FIRMWARE_GUIDE.md           Architecture, VERIFY items, bench checklist
└── VeloGuard_SeatPost/             Seat-post firmware (Arduino sketch)
    ├── VeloGuard_SeatPost.ino
    ├── config.h  pins.h
    └── FIRMWARE_GUIDE.md
```

Each sketch folder is self-contained: open the folder's `.ino` file and the IDE loads every `.cpp` / `.h` beside it. Nothing is shared between the two folders (`link_protocol.h` and several battery/power files are intentional duplicates), so a change to one is not picked up by the other.

---

## 1. Requirements

### Software

| Item | Version / setting |
|---|---|
| IDE | **Arduino IDE 2.x** |
| Board package | **esp32 by Espressif Systems**, **3.3.12** (target) or **2.0.17** (older, also builds clean) |
| Board | **Arduino Nano ESP32** |
| Pin numbering | **Tools > Pin Numbering > By GPIO number (legacy)** (required) |
| Libraries | None to install. `Wire` and the `BLE*` classes ship with the esp32 package. Wi-Fi is never started. |
| USB driver | None on Windows 10/11, macOS or Linux. The Nano ESP32 uses native USB. |

If Pin Numbering is left on the default, the build **stops with an `#error`** in `pins.h` instead of silently moving every pin. That message is expected, not a bug.

Install the board package in **Arduino IDE > Boards Manager > search "esp32" > esp32 by Espressif Systems**, and pick the version from the drop-down. The firmware was compiled and tested on 3.3.12 and 2.0.17 only; the Arduino-branded "Arduino ESP32 Boards" package was not part of that testing.

### Hardware

The firmware targets two custom boards, each carrying a Nano ESP32. Pin assignments live in each sketch's `pins.h`.

**Helmet board (v2)**

- Arduino Nano ESP32
- 2 × TI DRV2605L haptic drivers + LRA motors (right on `Wire`, left on `Wire1`; both at 0x5A on separate buses)
- MAX17048 fuel gauge (0x36, on the right-hand bus)
- Single-cell Li-ion, charger-detect (VBUS_DET, GPIO 1), battery button (GPIO 18), two green LEDs and one red status LED

**Seat-post board**

- Arduino Nano ESP32
- RFbeam **K-MD7** radar (UART 115200 8E1) behind a TPS22917 load switch (RADAR_EN, GPIO 11)
- TI **LP5569** LED driver (I2C 0x42, the "A" part) with 9 rear-light outputs
- MAX17048 fuel gauge (0x36), same bus as the LP5569
- Handlebar cable: two brake sensors (DRV5032FC, open-drain) and three buttons (left, hazard, right), all active-low
- Single-cell Li-ion, charger-detect (GPIO 6), battery button (GPIO 18) and status LEDs

**PCBs.** This repository contains firmware only. The board schematics and layouts are not included; the code refers to them as "helmet board v2" and "seat-post board" and cites design documents (`seatpost-board.md`, `radar.md`, `testing.md`, `wireless-link.md`) that are also not in the repo. Keep the board files and those documents with the hardware. The `pins.h` files and the table above are the contract between firmware and board: if you re-spin a board, update `pins.h` to match.

**Wired fallback (optional but recommended).** Seat-post TX (GPIO 43 / D1) goes to helmet RX (GPIO 44 / D0), 115200 8N1, with a common ground. Each side has a 100 Ω series resistor on the board. Every alert is sent on both Bluetooth and the wire; the helmet drops the duplicate.

---

## 2. Build and upload

Repeat for each unit. Do the **helmet first** (you will need its Bluetooth address, see section 3).

1. Download or clone this repo.
2. **File > Open** and select `VeloGuard_Helmet/VeloGuard_Helmet.ino` (or `VeloGuard_SeatPost/VeloGuard_SeatPost.ino`). The folder name must match the `.ino` name, which it already does.
3. **Tools** menu:
   - **Board:** Arduino Nano ESP32
   - **Pin Numbering:** By GPIO number (legacy)
   - **Port:** the Nano's serial port (see below)
   - Leave the other options (USB Mode, Partition Scheme, etc.) at their defaults.
4. **Sketch > Verify/Compile.** It should finish with no warnings. (A `#warning` appears only if you enable a `BENCH_ALLOW_*` flag, see section 4.)
5. **Sketch > Upload.**

**Command line (optional).** `arduino-cli` can build the same sketches, but the exact FQBN and the pin-numbering option name differ between board packages. Find them with `arduino-cli board details -b esp32:esp32:nano_nora`, and make sure the GPIO-number (legacy) option is selected, or the build will stop at the `#error` in `pins.h`. The IDE method above is the one the firmware was tested with.

### If the upload will not start

The firmware deep-sleeps when charging, when the battery is at cutoff, or after a long-press "off". A sleeping board may not show a serial port.

- Plug in USB (charging also puts the unit to sleep, so expect the port to come and go).
- **Double-tap the Nano's reset button** to enter the bootloader. The port changes to a "DFU" port; select it and upload again.
- If a board will not enumerate at all, follow Arduino's Nano ESP32 bootloader-recovery instructions (briefly connecting the B1 pin to GND while resetting forces the bootloader). B1 is a GPIO/strapping pin, so do this only for recovery.

### Serial console

Open **Tools > Serial Monitor** (any baud rate, native USB ignores it; 115200 is conventional), set line ending to "Newline", and press Enter to get a prompt. Type `help` for the command list.

| Unit | Useful commands |
|---|---|
| Both | `help`, `health`, `state`, `tasks`, `scan` (I2C), `i2c`, `gauge`, `off` |
| Helmet | `drv r|l`, `cal r|l`, `play left|right|both|lost|lowbatt`, `stop`, `inject <c>`, `fakehb on|off`, `mute on|off` |
| Seat post | `radar on|off`, `alert L|R|B`, `hb on|off`, `lights auto|off|tail|hazard|full`, `lights ch <0-8>`, `lights map`, `press l|r|h`, `brake on|off|auto`, `hazard on|off`, `pins` |

The boot log is held in a queue, so open the Serial Monitor, then reset the board to see the log from the first line.

---

## 3. First-time setup per unit

Edit the values in each sketch's `config.h` **before** the final upload. Items marked VERIFY in the code are values that have not been confirmed on real hardware; see each `FIRMWARE_GUIDE.md` for the full list and how to check each one.

### Helmet (`VeloGuard_Helmet/config.h`)

1. **Haptic calibration.** `CAL_RIGHT` and `CAL_LEFT` ship as "not calibrated". With the motors mounted run `cal r` and `cal l` in the console. Each prints a line; paste it into `config.h` and re-upload. The "NOT CALIBRATED" note in the log disappears.
2. **Note the Bluetooth address.** At start-up the helmet logs `this helmet's Bluetooth address ...`. You will need it for the seat post if more than one VeloGuard (or any other Nordic UART device) may be nearby.

### Seat post (`VeloGuard_SeatPost/config.h`)

1. **`HELMET_ADDRESS`** (line ~265): empty means "connect to any device advertising the Nordic UART service". Set it to the helmet's address (`"aa:bb:cc:dd:ee:ff"`) in car parks or anywhere other such devices exist. Devices with other addresses are then ignored.
2. **Brake sensor flags:** `BRAKE_L_FITTED` is **`false` in the repo as shipped** and `BRAKE_R_FITTED` is `true`. A brake input with no sensor reads high and would hold the brake light on, so set each flag to match what is actually connected. Set both to `true` once both sensors are fitted.
3. **LED map:** run `lights ch 0` ... `lights ch 8` and note which LED lights for each output, then edit `RED_CH`, `LEFT_CH`, `RIGHT_CH`. The build fails if an output is used twice or left out.
4. **Radar angle sign:** `RADAR_ANGLE_SIGN_RIDER_LEFT` (default `+1`). Run `radar on`, walk past on the rider's left behind the bike, and confirm the side is `L`. Flip the sign if it is `R`.
5. **Radar and alert thresholds** (80 m range, 8 s / 4 s time-to-reach, 15 dB detection threshold, side-offset limits) are all marked VERIFY and are intended to be tuned from road tests.
6. **LP5569 address** is `0x42` for the "A" part. If `scan` shows `0x32`, you have the non-A part; change `LP5569_I2C_ADDR`.

### Pairing

The seat post is the Bluetooth **central** (scans for and connects to the helmet); the helmet is the **peripheral** advertising as `VG-Helmet` on the Nordic UART Service (`6E400001-B5A3-F393-E0A9-E50E24DCCA9E`). The seat post writes alerts to the receive characteristic `6E400002-...`. There is no bonding or encryption yet; address filtering via `HELMET_ADDRESS` is the only pairing mechanism.

Power the helmet, then the seat post. On the seat post, `state` should show Bluetooth `CONNECTED`. The seat-post status LED shows red 1 Hz while it is not connected.

---

## 4. Feature flags and bench mode

Each `config.h` begins with `FEATURE_*` flags (gauge, haptics / radar / lights, BLE, wired link, console, sleep, watchdog). Set one to `0` to build without that module; it reports `DISABLED` and creates no task. All combinations were built clean.

`BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE` (helmet) and `BENCH_ALLOW_LOADS_WITHOUT_GAUGE` (seat post) let you run the loads from a bench supply with no battery gauge. This disables low-voltage protection. **Never ship with these set to `1`.**

---

## 5. Safety behaviour worth knowing

- **Load rule.** Motor-driver ENs (helmet) and the radar and LED driver (seat post) stay off until the power task has confirmed a fresh gauge reading above `CUTOFF_MV` (3300 mV, VERIFY), no charger, and a settled gauge. This takes about 1.1 s after power-on. The ENs are driven low first thing in `setup()`.
- **Watchdogs.** The hardware task watchdog is 1 s. On the helmet, three watchdog resets in a row latch the drivers off until a power cycle or button off/on. On the seat post the loads are **not** latched off; the rear lights stay available, and a watchdog reset starts crash hazards, which clear only with a button off/on or a power cycle.
- **Sleep.** Charging, cutoff and long-press-off all put the unit in deep sleep. Wake sources are the battery button, charger removal and a cutoff timer. Handlebar lines are not wake sources.
- **Do not use** GPIO 0, 3, 45 or 46 (strapping pins; 0, 45 and 46 also drive the Nano's RGB LED).

---

## 6. Testing

Both units have a bench checklist in their `FIRMWARE_GUIDE.md` (start-up, I2C, gauge, cutoff, charging, button, haptics / radar, link, watchdog, sleep current). A sensible order for a new build:

1. Helmet alone: boot log shows EN pins at 0, gauge found at 0x36, then `drivers ALLOWED`; `scan`; `gauge`; `play left|right|both`; `cal r|l`.
2. Seat post alone: boot log shows `loads ALLOWED`; `lights ch 0..8`; handlebar presses; `radar on` and walk toward it.
3. Together: `state` shows Bluetooth connected on both; `alert L|R|B` on the seat post buzzes the correct side of the helmet; unplug the wire and alerts still arrive; `hb off` gives link lost on the helmet after 2 s.

The simulation and PC tests described in the guides ran against software models of the chips. Real Bluetooth radios, I2C electricals, sleep current, motor feel and on-road radar behaviour have **not** been tested and are listed as VERIFY items.

---

## 7. Versions

Current firmware versions: helmet **1.0.3**, seat post **1.2.2** (set by `FW_VERSION` in each `config.h` and matched in each `FIRMWARE_GUIDE.md`). Bump both places when you release.

The shipped seat-post defaults (`BRAKE_L_FITTED = false`, `HELMET_ADDRESS = ""`, uncalibrated helmet motors) are bench defaults, not final settings.

---

## License

MIT, see [LICENSE](LICENSE).
