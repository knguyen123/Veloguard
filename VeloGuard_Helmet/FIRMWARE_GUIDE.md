# VeloGuard helmet firmware 1.0.3

Arduino IDE 2.x, board "Arduino Nano ESP32", Tools > Pin Numbering > "By GPIO number (legacy)". Builds with no warnings on the esp32 board package 3.3.12 (Espressif, as specified) and on 2.0.17 (the older package). The build stops with a clear message if pin numbering is left on the default.

## Tasks

| Task | Core | Priority | Period | Owns | Watched by |
|---|---|---|---|---|---|
| haptics | 1 | 5 | queue wait, at most 20 ms | both DRV2605L, both EN pins, pattern player, calibration | hardware task watchdog (1 s) |
| power | 1 | 4 | 100 ms | MAX17048, driver permission, cutoff, charger, button, LEDs, sleep | hardware task watchdog (1 s) |
| link | 0 | 3 | 20 ms | Bluetooth, wired port, parser, link-loss timer | supervisor heartbeat |
| supervisor (loop) | 1 | 1 | 250 ms | health table, log output, console | none |

The ESP-IDF task watchdog has one timeout for every watched task, so haptics and power share 1 s.

## The EN rule (priority 1)

An EN pin is high only while all of these hold:

- the power task published "allowed" less than 1 s ago;
- no shutdown is pending;
- the drivers were not latched off.

The power task allows the drivers only with a gauge reading under 1 s old, VCELL at or above CUTOFF_MV (CUTOFF_MV + 50 mV after a low reading), no charger, and at least 1 s since the gauge was configured.

The haptics task checks the rule on every pass and drops EN itself. The power task reads the EN pins back and forces them low if they stay high 100 ms without permission. Three watchdog resets in a row latch the drivers off until a power cycle or an off/on with the button.

## Files

| File | What it does |
|---|---|
| VeloGuard_Helmet.ino | setup(): EN low first, pins, logging, health, shared state, reset reason, I2C, boot gate after a wake, modules. loop(): supervisor |
| config.h | Feature flags, every timing and threshold, DRV2605L register values with datasheet sections, stored calibration per motor |
| pins.h | GPIO numbers with Nano labels, I2C addresses, EN-low, sleep-hold and wake-pin helpers |
| log.h / .cpp | Tagged, leveled logging through a queue; never blocks; only the supervisor writes to USB |
| health.h / .cpp | Per-module state, heartbeat, error count and last error |
| app_state.h / .cpp | The only link between modules: snapshots, command queues, driver permission, forced-off latch, shutdown handshake, task list |
| i2c_bus.h / .cpp | Wire and Wire1: mutex per bus, 5 ms timeout, every return code mapped, 9-pulse recovery, internal pull-ups off after every begin |
| supervisor.h / .cpp | Reset reason, watchdog-reset counter in RTC memory, watchdog timeout, heartbeat checks, 10 s health line |
| console.h / .cpp | USB debug console (commands below) |
| max17048.h / .cpp | Gauge registers (datasheet Table 2): VCELL, SOC, HIBRT, VALRT, STATUS/CONFIG alert clearing, sleep preparation |
| power.h / .cpp | Power task: commands, charger, button, inactivity, EN backstop, LEDs, shutdown sequence |
| power_battery.cpp | Gauge reads, alert, cutoff (alert plus a confirming reading, or 3 readings), low-battery warning, driver permission |
| power_sleep.cpp | Deep sleep per reason (wake sources, EN held low, gauge prepared) and the boot gate after a wake |
| power_internal.h | Shared state of the power files |
| status_leds.h / .cpp | Battery and status LED patterns from the brief |
| drv2605l_regs.h | DRV2605L register addresses and bits (datasheet section 8.6) |
| drv2605l.h / .cpp | One DRV2605L: identify, configure from config.h, read-back, standby, sequence, GO, dump. Refuses to set the one-time-memory bit |
| haptic_patterns.h | Pattern table: motors, sequencer slots, plays, priority; compile-time checks |
| haptics.h / .cpp | Haptics task: EN control, driver bring-up and retry, command handling and priorities |
| haptics_player.cpp | Start, poll, repeat and stop patterns; brownout re-configure; fault flags after each pattern |
| haptics_cal.cpp | Auto-calibration on request, test buzz, prints the line to paste into config.h |
| haptics_internal.h | Shared state of the haptics files |
| link_protocol.h | Command characters, identical to the seat post |
| link.h / .cpp | Link task: parser, wired blanking after garbage, duplicate filter, link-loss timer |
| link_ble.h / .cpp | "VG-Helmet" peripheral, Nordic UART service, receive characteristic, advertising restart |
| link_wired.h / .cpp | Serial0 on GPIO 44/43, 115200 8N1 |

## Behaviour beyond the brief

These follow the Phase 0 defaults.

| Situation | Behaviour |
|---|---|
| Cutoff while running | Gauge alert plus one confirming reading, or 3 low readings in a row. Then red fast flash for 3 s and deep sleep. Wakes on the 10 min timer, or on the button, which shows the cutoff flash again if the cell is still low |
| Charging | VBUS_DET low for 3 samples (300 ms), then deep sleep. Wakes when the charger is unplugged |
| Off (long press, 2 s) | Waits for release (up to 5 s), gauge to hibernate, deep sleep, wakes on the button. The press that wakes it never turns it off again |
| Wake pin already active at sleep | Left out of the wake set and logged; a 2 s timer wake is added and the boot gate re-arms properly |
| Wired port | Any non-command byte blanks the wired input for 100 ms (the seat post's boot text contains L, R, B and H). CR and LF are ignored without blanking |
| Same alert on both links within 50 ms | Played once |
| Link lost | Red 1 Hz blink. The buzz plays once when the link drops, not while searching at boot |
| Driver fails to configure or stops answering | Its EN goes low and it is retried every 2 s; the other side keeps working; fault code 1 |
| Driver lost its settings (brownout) | Detected before the next pattern and re-configured |
| FEATURE_SLEEP 0 | Stays awake with everything off and restarts when the wake condition happens |

## LEDs

Highest priority first:

| Priority | Pattern |
|---|---|
| 1 | One-shot shows: power-on sequence then battery level 5 s, button battery level 5 s, cutoff fast flash 3 s |
| 2 | Fault code every 3 s: 1 red blink = drivers, 2 = gauge, 3 = link |
| 3 | Link searching or lost: red 1 Hz |
| 4 | Low battery: red double blink every 5 s |
| 5 | Running, link up: one green blip every 5 s |

An unknown battery level shows red steady. Charging and off are dark.

## Console (USB serial, any baud, press Enter)

`help`, `health`, `state`, `tasks`, `scan`, `i2c`, `gauge`, `drv r|l`, `cal r|l`, `play left|right|both|lost|lowbatt`, `stop`, `inject <c>`, `fakehb on|off`, `mute on|off`, `off`.

## VERIFY items (all in the code, marked VERIFY)

| # | Item | Where | How to check |
|---|---|---|---|
| 1 | CUTOFF_MV = 3300 | config.h | 3.1 V + measured sag at a driver VDD pin, strongest effect on both motors, low battery |
| 2 | DRIVER_REENABLE_HYST_MV = 50 | config.h | EN does not chatter near the cutoff |
| 3 | GAUGE_WAKE_SETTLE_MS = 1000 | config.h | After off mode, time until VCELL updates every 250 ms again |
| 4 | LOW_BATT_REPEAT_MS = 120 s, CUTOFF_RETRY_MS = 10 min | config.h | Agreed starting values; confirm on the bench |
| 5 | CAL_RIGHT / CAL_LEFT | config.h | Run `cal r` and `cal l` with the motors mounted; paste the printed lines |
| 6 | DRV_RETRY_MS (EN low 2 s) | config.h | Whether EN low clears a driver whose I2C hung in standby (datasheet 8.3.11) |
| 7 | WIRED_BLANK_AFTER_INVALID_MS = 100 | config.h | Reset the seat post with the cable in: no alert fires; real alerts still pass |
| 8 | LINK_DEDUP_WINDOW_MS = 50 | config.h | Against the seat post's real send timing on both links |
| 9 | LINK_SHUTDOWN_ACK_TIMEOUT_MS = 1000 | config.h | Bluetooth shuts down well inside it |
| 10 | Stack sizes (4096 each) | config.h | `tasks`: keep at least 25 % (1024 bytes) free after a full test |
| 11 | WDT_RESET_FAULT_COUNT = 3 | config.h | Force watchdog resets; count survives and latches fault code 1 |
| 12 | Pattern effects | haptic_patterns.h | Blindfold test |
| 13 | EN pins at start-up | pins.h | Scope both EN nets through power-on, reset, upload, sleep and wake: below 0.5 V |
| 14 | Boot log retention | log.cpp | Reset, wait 5 s, open the terminal: log from the first line |
| 15 | Advertising | link_ble.cpp | Seat post finds "VG-Helmet" (name in the scan response) on the package you use |
| 16 | Off-mode current | power_sleep.cpp | 0.3-1 mA at J201 (testing.md 8.4); GAUGE_INT high while asleep |

## Bench checklist per module

| Module | Checks |
|---|---|
| Start-up | Boot log shows EN pins 0, both buses' SDA/SCL = 1, gauge found at 0x36. EN stays at 0 V until "drivers ALLOWED" (about 1.1 s). Without a cell: buses read 0, "gauge not found", fault code 2, EN never rises |
| I2C | `scan` (EN high now: 0x36 and 0x5A on i2cR, 0x5A on i2cL). `i2c`: errors 0, longest transaction under 5000 µs |
| Gauge | `gauge`: VCELL within 20 mV of a meter at two cell voltages, HIBRT 0x0000, VALRT 0xA5FF |
| Permission and cutoff | Bench supply in place of the cell. Lower it below CUTOFF_MV: EN low within about 0.35 s, then cutoff flash and sleep. Raise it to 3.4 V and press the button: cutoff flash again. Raise it above 3.5 V: the next timer wake runs |
| Charging | Plug the charger: LEDs off, sleep within 0.5 s, orange LED on. Unplug: wakes and runs |
| Button | Short press: battery level 5 s. Long press: off after release. Press again: on, and the waking press does not turn it off |
| Haptics | `play left`, `right`, `both`, `lost`, `lowbatt` each feel right on the right side(s). `play lowbatt` then `play left` at once: left interrupts. `play lost` then `play lowbatt`: low battery dropped (log says so) |
| Calibration | `cal r`, `cal l` with motors mounted: PASS and LRA period about 5.0 ms. Paste, rebuild: the "NOT CALIBRATED" note is gone |
| Link (wired) | Cable in, seat post sending: "Link up (wired)", alerts play. Pull the cable: "LINK LOST" after 2 s, lost buzz, red blink. Plug back in: link up |
| Link (Bluetooth) | Seat post connects: `state` shows Bluetooth connected. Power-cycle the seat post: advertising restarts, it reconnects |
| Link loss on the bench | Without a seat post: `fakehb on` brings the link up, `fakehb off` gives LINK LOST 2 s later. With the seat post: `mute on` ignores it (LINK LOST after 2 s), `mute off` brings it back |
| Watchdog | Temporarily add an endless loop in the power task: reset within about 1 s, "task watchdog" in the next boot log; after 3 in a row, fault code 1 and EN stays low |
| Sleep current | Off mode at J201: 0.3-1 mA (item 16) |
| Feature flags | Each flag at 0 still builds and runs; with FEATURE_GAUGE 0 the drivers stay off unless BENCH_ALLOW_DRIVERS_WITHOUT_GAUGE is 1, which prints a warning every 5 s |

## What was verified before delivery

- **Compiled with no warnings** on esp32 3.3.12 and 2.0.17, and in both USB modes.
- **Feature flags:** each flag at 0 alone, all at 0, and bench mode, all built clean.
- **Host simulation:** the real task code ran in simulated time against models of the MAX17048, both DRV2605Ls, the pins, the wired port and deep sleep, with Bluetooth replaced by injected bytes. 24 runs passed, covering:
  - normal riding;
  - the seat post's boot text;
  - no cell;
  - a dead driver, and a driver brownout;
  - calibration;
  - a frozen power task;
  - low battery and cutoff, by gauge alert and by 3 readings;
  - every wake path;
  - charging;
  - off with the button released and held;
  - repeated watchdog resets.

  An EN-rule checker ran throughout and found no violation. Typical results: an alert reaches the motor 10 ms after its byte arrives, EN drops at the next 100 ms power pass after a gauge alert, and EN drops within 1.0 s of the power task stopping.
- **Not covered by the simulation:** the Bluetooth library itself, real I2C electrical behaviour, sleep current, and motor feel. These are the bench items above.
