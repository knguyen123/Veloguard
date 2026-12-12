# VeloGuard seat-post firmware 1.2.2

Arduino IDE 2.x, board "Arduino Nano ESP32", Tools > Pin Numbering > "By GPIO number (legacy)". Builds with no warnings on the esp32 board package 3.3.12 and on 2.0.17. The build stops with a clear message if pin numbering is left on the default.

What it does:

- runs the K-MD7 radar;
- sends 'B', 'L' and 'R' alerts plus a heartbeat to the helmet over Bluetooth and the wire: one alert per new car, fast repeated pulses when it is urgent (turn signal on with a car coming on that side or behind, or a car in line about to pass close);
- drives the rear lights from the handlebar: dim red tail, full red on either brake, left / right turn signals, hazards;
- flashes hazards after a crash.

Battery, charging, button, status LEDs and sleep reuse the helmet's code. The radar never touches the lights.

**Changes in 1.2.2:**

- **Side threshold:** `SIDE_MIN_OFFSET_CM` 80 → 60 cm, so a car is called `L` or `R` when its average line is 60 cm off the rider's (kept until it falls below 30 cm). It is also the "other side" limit used for turn alerts.

**Changes in 1.2.0 (radar alerts reworked):**

- **One alert per car.** A car that becomes a threat gets one alert (its side if known, else 'B') and is not repeated every 3 s any more.
- **Urgent = fast pulses.** The same command is re-sent every 600 ms while the danger lasts, so the helmet keeps buzzing on that side. No helmet change needed.
  - **Turn signal on:** a car on that side, or behind, reaching the rider within 8 s pulses the turn side ("not safe to move over"). Only a car clearly on the other side is ignored.
  - **Close pass:** a car in line with the rider (average line within 1.5 m) reaching the rider within 4 s pulses its side, 'B' if not known. Cars passing in the next lane stay at one alert.
- **Targets merged into vehicles.** The radar's several points per car (bumper, mirrors, wheels) are grouped and followed by predicted distance instead of radar ID, so one car is one vehicle. This removes the repeat alerts and the side flipping to 'B'.
- **Radar detection threshold** 12 → 15 dB (THOF) to drop weak clutter. VERIFY range on the road.
- The radar reads the turn signal from the lights task each frame. `state` shows vehicles and any urgent alert; `radar on` logs one line per vehicle and every alert.

**Changes in 1.1.8:**

- **Crowded places (car parks):** with `HELMET_ADDRESS` set, devices with other addresses that advertise the same Nordic UART service are now dropped inside the scan callback. Before, the last one seen overwrote the helmet and each stopped the scan, so the helmet could be missed. Leave `HELMET_ADDRESS` empty only where no other device uses the service.

**Changes in 1.1.7:**

- **Bluetooth diagnostics:** the "found ..." line now shows the address type, signal strength and the name the device advertised (the old line printed a fixed "VG-Helmet" label for any device with the helmet service). The helmet logs `this helmet's Bluetooth address` at start-up. To pair a seat post with one helmet, put that address in `HELMET_ADDRESS` in config.h. Skipped devices are now logged at info level.

**Changes in 1.1.6:**

- **Lights blanked before power-off:** when charging, a long-press off, cutoff or any loss of load permission removes the lights, the firmware now first writes all-zero PWM to the LP5569 and then drops LED_EN (`LEDs blanked before power-off` in the log). If the chip ever keeps its power or enable, the LEDs still go dark instead of holding the last frame through sleep.

**Changes in 1.1.5:**

- **Brake sensors fitted:** `BRAKE_L_FITTED` / `BRAKE_R_FITTED` (config.h). With the inverted brake sensors, an input with no sensor connected reads high and would hold the brake on. Set the empty side to `false` and it is ignored (a warning is logged at start-up). Leave both `true` once both sensors are fitted.

**Changes in 1.1.4:**

- **Tail light:** dimmer again: TAIL_PWM 15/255 (was 30). The brake light stays at 255. VERIFY it is still visible in daylight.
- **Brake sensors inverted:** with `BRAKE_ON_MAGNET_FAR = true` (config.h) the magnet near the sensor is the default (dim tail light) and moving the magnet away brightens the reds. Set it to `false` for the old behaviour. An unplugged or broken brake cable now reads as braking; a brake line shorted to ground reads as not braking.

**Changes in 1.1.3 (bench diagnostics):**

- **Console `pins`:** prints the raw level of the five handlebar pins and a count of raw high-to-low edges per line (no debounce). `pins on` prints whenever a pin changes; `pins off` stops. Use it to see whether a button ever reaches its GPIO.

**Changes in 1.1.1:**

- **Turn signals:** the three ambers of a side now blink together (350 ms on, 350 ms off, about 1.4 Hz) instead of sweeping one after another.
- **Tail light:** dimmer when not braking: TAIL_PWM 30/255 (was 60). The brake light stays at 255.

**Changes in 1.1.0:**

- **LED map:** which LP5569 output drives which LED is now a table in config.h (`RED_CH`, `LEFT_CH`, `RIGHT_CH`). On the built board, outputs 0–2 lit the rider's left ambers, so the default now swaps reds and left: red 3–5, left 0–2, right 6–8. `lights ch <0-8>` lights one output at a time to confirm the real map.
- **Handlebar:** brakes and the three buttons now work (handlebar.cpp, rear_signals.cpp).

## Tasks

| Task | Core | Priority | Period | Owns | Watched by |
|---|---|---|---|---|---|
| radar | 1 | 5 | 10 ms | RADAR_EN, radar UART (UART1, 115200 8E1), K-MD7 parser, tracker and alert decision | hardware task watchdog (1 s) |
| power | 1 | 4 | 100 ms | MAX17048, load permission, cutoff, charger, button, status LEDs, sleep | hardware task watchdog (1 s) |
| lights | 1 | 3 | 10 ms | LED_EN, LP5569, handlebar inputs, turn / hazard state | hardware task watchdog (1 s) |
| link | 0 | 3 | 20 ms | wired transmit, heartbeat, sends alerts | supervisor heartbeat (0.5 s) |
| ble | 0 | 2 | 50 ms, plus blocking connects | Bluetooth central: scan, connect, write | supervisor heartbeat (30 s) |
| supervisor (loop) | 1 | 1 | 250 ms | health table, log output, console | none |

The Bluetooth library's connect call blocks; on 2.0.x it has no timeout at all. That is why it has its own low-priority task: heartbeats and alerts never wait for it.

## The load rule

The radar switch (RADAR_EN) and the LED driver (LED_EN) are on only while all of these hold:

- the power task published "allowed" less than 1 s ago, based on a fresh gauge reading at or above CUTOFF_MV, no charger, and the gauge settled;
- no shutdown is pending;
- nothing forced the loads off.

The radar and lights tasks check the rule on every pass and switch off by themselves. The power task reads both enables back and forces them low if one stays high 200 ms without permission.

**Unlike the helmet, repeated watchdog resets do not latch the loads off.** The rear lights are what the rider has left when the firmware fails.

## Alerts (radar_track.cpp)

Every radar frame (about 17 a second): merge targets into vehicles, follow them, work out each vehicle's level, decide what to send. All thresholds are in config.h and all are VERIFY on the road.

| Step | Rule |
|---|---|
| Merge | Targets at the same speed (within 6 km/h) and within 7 m of each other along the road are one cluster; inside 30 m they must also be within 2.5 m sideways, so two cars side by side stay apart |
| Follow | Each cluster is matched to the vehicle whose predicted distance (last distance minus closing speed × time) is within 6 m, at a similar speed (15 km/h). A leftover cluster just behind a matched vehicle (10 m, same speed, beside it) is another piece of the same car. Otherwise it is a new vehicle. Missed up to 250 ms: keeps its level. Forgotten after 1.5 s |
| Side | y = distance × sin(angle), averaged over the vehicle. Called when all hold: at least 10 samples, \|mean\| ≥ 60 cm, standard error ≤ 35 cm, \|mean\| ≥ 3 standard errors. Kept until \|mean\| falls below 30 cm |
| Threat | Closing at 8 km/h or more, within 80 m, and within 20 m or reaching the rider in under 8 s |
| Advisory | Each new threat gets **one** alert: its side if known, else 'B'. A car within 1.5 s of the last advisory rides on it |
| Urgent: turn | Turn signal on (not hazards), and a car within 80 m, closing, reaching the rider within **8 s**, on that side or behind. A car clearly on the other side (mean past 80 cm, 2 standard errors) is ignored. Pulses on the **turn side** |
| Urgent: close pass | A car whose average line is within **1.5 m** of the rider's (after 3 frames) reaching the rider within **4 s**. Pulses on its side, 'B' if not known |
| Pulses | Urgent re-sends its command every **600 ms** while it lasts (the helmet keeps playing it). Sides that disagree give 'B'. Never two commands within 400 ms |

What the rider feels (helmet patterns unchanged):

| Situation | Helmet |
|---|---|
| Car coming in the next lane | One alert on that side (or both if the side is not known yet) |
| Car coming in line behind | One alert both sides, then continuous pulses both sides from about 4 s before it reaches the rider |
| Left signal on, car on the left or behind within 8 s | Continuous left pulses until the car has passed or the signal is cancelled |
| Right signal on, car on the right or behind within 8 s | Continuous right pulses |

Simulated on a PC (`radar_track.cpp` unchanged, 10 runs per case, three points per car with shuffled radar IDs, 10 % missed points, ±30° field of view):

| Case | 0.5° and 1° angle noise | 2° angle noise |
|---|---|---|
| Car in the next lane, no signal | 1 alert on the correct side, no urgent | 1–2 alerts, no urgent |
| Car in line, no signal | 1 alert 'B', urgent 'B' from ~44 m (40 km/h) | Same |
| Left signal, car on the left | Urgent 'L' from ~79 m, no advisory | Same |
| Right signal, car behind | Urgent 'R' from ~79 m | Same |
| Right signal, car on the left | 1 alert 'L', no urgent | Urgent 'R' in 3 of 10 runs near 26 m |
| Two cars 6 s apart | 2 alerts | 2–3 alerts |
| Walker in line at 6 km/h | Nothing | Nothing |

Real angle noise on a moving bike is unknown (radar.md 10).

## Radar start-up (radar_start.cpp)

Sequence:

1. RADAR_EN high, wait 5 ms.
2. Attach the UART pins.
3. Send INIT every 250 ms until it answers (up to 3 s; the data sheet gives no boot time).
4. GRPS: read the parameters.
5. Write only the settings that differ (range, speed, direction, threshold, filter, zone), each waiting for its response.
6. GRPS once more to check them.
7. RDOT 0x28: the radar now streams TDAT + DONE every frame.

**Failures:** a missing response (300 ms), a frame gap over 1 s, or no answer to INIT switches the radar off, reports fault code 1, and retries after 2 s.

**Power-off order:** finish sending, TX pin to a plain low output, then RADAR_EN low.

**Parser:** no checksum exists. A message must have a known header and a length that fits its type, otherwise it is skipped one byte at a time until a header lines up.

## Lights (lights.cpp, lp5569.cpp)

The LP5569 uses direct PWM only; the program engines are unused.

**Start:**

1. LED_EN high, wait 3 ms.
2. CONFIG = 0.
3. MISC = internal clock + auto-increment, charge pump off.
4. Clock output off.
5. Currents: 25.5 mA per channel.
6. PWM = 0.
7. CHIP_EN, then wait for STARTUP_BUSY to clear.
8. Read back CONFIG, MISC and one current register.

**LED map** (config.h, VERIFY): `RED_CH = {3, 4, 5}`, `LEFT_CH = {0, 1, 2}`, `RIGHT_CH = {6, 7, 8}`, order inside each list does not matter. A compile-time check stops the build if an output is used twice or left out. Currents are set per output from the map.

**Behaviour** (seatpost-board.md 9):

| Input | Lights |
|---|---|
| Riding | Reds at TAIL_PWM (15/255) |
| Either brake engaged (magnet away from its sensor, `BRAKE_ON_MAGNET_FAR`) | Reds at 255; ambers unaffected |
| Left / right press | That side's three ambers blink together: on 350 ms, off 350 ms, repeat (about 1.4 Hz); the first blink starts on |
| Same side again | Cancel |
| Other side while one runs | Switch sides |
| 20 s after the last press | Auto-cancel |
| Hazard press | All six ambers flash together, 330 ms on / off; overrides a turn signal; no timeout |
| Hazard again | Off; no turn signal resumes |
| Left / right during hazards | Ignored |
| Hazard press during crash hazards | Clears the crash latch (hazards off) |

**Inputs** (handlebar.cpp): all five lines active low. They are sampled every 10 ms.

- **Debounce:** buttons 20 ms, brakes 10 ms (two matching reads).
- **Stuck button:** a button held 10 s is flagged stuck and ignored until released, and health goes DEGRADED.
- **Brakes:** have no stuck limit, since holding one at a light is normal. They are inverted by `BRAKE_ON_MAGNET_FAR = true`: line low (magnet near) = default tail light, line high (magnet away) = braking. A brake line shorted to ground therefore reads as NOT braking, so check the wiring.
- **Brake input with no sensor:** set `BRAKE_L_FITTED` / `BRAKE_R_FITTED` to `false` for it, or it reads as braking.
- **Unplugged cable:** the buttons read as nothing pressed. The brake lines read high, which means braking, so the reds stay at full brightness.
- **Brake latency:** in simulation, about 20–30 ms from the line to the LEDs, plus the sensor's own 50 ms sampling.

**Other:**

| Item | Behaviour |
|---|---|
| Writes | PWM is written only when the frame changes |
| Health check | Once a second, CONFIG is checked for CHIP_EN, which catches a chip that reset itself |
| Faults | Three failed writes, or a failed start: LED_EN low, fault code 3, retry after 2 s |

**Hazard latch:** set by a task-watchdog, interrupt-watchdog or panic reset. It is kept in RTC memory, so it survives later automatic resets and charging sleeps. It clears only when the rider turns the unit off and on with the button, or on a power cycle.

## Link (link.cpp, link_wired.cpp, link_ble.cpp)

**Sending:**

- Every command goes out on both the wire (Serial0 TX, GPIO 43, 115200 8N1) and Bluetooth; the helmet drops the duplicate.
- The heartbeat 'H' goes out every 500 ms. It stops during a shutdown, so the helmet reports the link lost.
- Sends never wait. A full buffer drops the byte and counts it.

**Bluetooth:**

1. Active scan for any device advertising the Nordic UART Service (the helmet's).
2. Connect.
3. Write without response to 6E400002-….
4. On a drop, scan again.

HELMET_ADDRESS limits it to one helmet (pairing is still an open design question).

## LEDs

Highest priority first. Same patterns as the helmet, different fault meanings.

| Priority | Pattern |
|---|---|
| 1 | One-shot shows: power-on sequence then battery level 5 s, button battery level 5 s, cutoff fast flash 3 s |
| 2 | Fault code every 3 s: 1 red blink = radar, 2 = gauge, 3 = lights |
| 3 | Not connected to the helmet by Bluetooth: red 1 Hz |
| 4 | Low battery: red double blink every 5 s |
| 5 | All fine: one green blip every 5 s |

## Files

| File | What it does |
|---|---|
| VeloGuard_SeatPost.ino | setup(): loads low first, pins, logging, health, state, reset reason (hazard latch), I2C, boot gate, modules. loop(): supervisor |
| config.h | Feature flags, every timing and threshold, with sources and VERIFY notes |
| pins.h | GPIO map (seatpost-board.md 2), load-off, sleep-hold and wake-pin helpers |
| log, health, app_state | As on the helmet. app_state carries the load permission, hazard latch, radar, lights, handlebar and link snapshots, alert queue, console test inputs, shutdown handshake |
| i2c_bus | One bus (GPIO 1/2): gauge 0x36 + LP5569 0x42 |
| max17048, status_leds, power, power_battery, power_sleep, power_internal.h | Helmet code with "drivers" replaced by "loads". Low battery shows on the LED only |
| supervisor | Reset reason, watchdog counter, hazard latch, watchdog setup, health line |
| console | USB console (below) |
| kmd7.h / .cpp | K-MD7 packets: build commands, parse messages, decode TDAT / DONE / VERS. No hardware: tested on a PC |
| radar.h / .cpp, radar_start.cpp, radar_internal.h | Radar task: power, UART, frames; the start-up sequence |
| radar_track.h / .cpp | Threat, side and send decisions. No hardware: tested on a PC |
| lp5569_regs.h, lp5569.h / .cpp | LP5569 registers (TI SNVSAP8A addresses, Linux driver bit positions) and start / PWM functions |
| lights.h / .cpp | Lights task |
| handlebar.h / .cpp | Debounced brake and button inputs, stuck-button check |
| rear_signals.h / .cpp | Turn / hazard state and the nine PWM values for any moment (no hardware) |
| link_protocol.h | Command characters (identical to the helmet's copy) |
| link, link_wired, link_ble | Link task, wired transmit, Bluetooth central |

## Console (USB serial, any baud, press Enter)

`help`, `health`, `state`, `tasks`, `scan`, `i2c`, `gauge`, `radar on|off` (one line per vehicle: points merged, distance, closing speed, time to reach, angle, sideways offset, side, level; plus every alert), `alert L|R|B`, `hb on|off`, `lights auto|off|tail|hazard|full`, `lights ch <0-8>` (one output only), `lights map`, `press l|r|h`, `brake on|off|auto`, `hazard on|off`, `off`.

`state` now also prints brake / turn / hazard state and each handlebar line with its press count.

## VERIFY items (all in the code, marked VERIFY)

| # | Item | Where | How to check |
|---|---|---|---|
| 1 | CUTOFF_MV = 3300 | config.h | 3.2 V + measured sag at J501 pin 3 during radar bursts with hazards on, near empty |
| 2 | RADAR_ANGLE_SIGN_RIDER_LEFT = +1 | config.h | `radar on`, walk past on the rider's left behind the bike: y must be positive and side 'L' |
| 3 | Alert, urgency and side thresholds (TTC 8 s / 4 s, close pass 1.5 m, 80 m) | config.h | Road tests (radar.md 5, testing.md) |
| 3a | THOF 15 dB | config.h | Cars still picked up at 80 m and beyond with `radar on`; if late, back to 12 |
| 3b | Merge settings | config.h | `radar on` behind a car: one vehicle with 2–4 points, not two vehicles |
| 3c | URGENT_REPEAT_MS = 600 | config.h | Urgent pulses feel continuous on the helmet, not stuttering |
| 4 | RPST byte offsets | kmd7.h | First boot log: no "still reads … after writing" warning, and a second start says "settings already as configured" |
| 5 | Whether the K-MD7 keeps settings | radar_start.cpp | Power-cycle: settings already as configured → they persist (written once only) |
| 6 | Radar boot time, response timeout, minimum off time | config.h | Boot log "start-up took N ms"; scope RADAR_VCC decay for RADAR_MIN_OFF_MS |
| 7 | Radar TX pin low while off | radar.cpp, pins.h | Scope GPIO 13 / J501 RX: 0 V whenever RADAR_EN is low |
| 8 | LP5569 address 0x42 | config.h | `scan` with lights on shows 0x42 (0x32 = the non-A part) |
| 9 | EXTERNAL_POWER bit not written | lp5569_regs.h | All nine LEDs light with the charge pump off; if not, find the bit in the LP5569 data sheet |
| 10 | TAIL_PWM = 15, currents 25.5 mA | config.h | Daylight brightness through the fiber and diffuser; LP5569 temperature in the enclosure |
| 11 | Gauge settle, cutoff retry, hysteresis | config.h | Same as the helmet |
| 12 | LINK_SHUTDOWN_ACK_TIMEOUT_MS = 1000 | config.h | Bluetooth shuts down inside it |
| 13 | Stack sizes | config.h | `tasks` after a ride: at least 25 % free |
| 14 | Bluetooth central | link_ble.cpp | Finds and connects to the helmet on the board package you use, and reconnects after the helmet restarts |
| 15 | Off-mode current | power_sleep.cpp | 0.3–1 mA at J201 with radar and LEDs held off |
| 16 | Boot log retention | log.cpp | As on the helmet |
| 17 | LED map RED_CH / LEFT_CH / RIGHT_CH | config.h | `lights ch 0` … `lights ch 8`; write down which LED lights (rider's left/right) and edit the three lines |
| 18 | Turn blink timing (350 on / 700 period), 20 s timeout | config.h | Looks right through the fiber and diffuser |
| 19 | Debounce 20 ms / 10 ms, stuck 10 s | config.h | Logged button and brake data (testing.md 3) |

## Bench checklist

| Module | Checks |
|---|---|
| Start-up | Boot log: RADAR_EN and LED_EN read 0, SDA/SCL = 1, gauge at 0x36. Both stay at 0 V until "loads ALLOWED" (about 1.1 s) |
| LED map | `lights ch 0` through `lights ch 8`, then `lights auto`. Fix config.h if any output is not where the map says. `lights map` prints the map in use |
| Lights | Tail light dim red about 1.1 s after power-on, on the reds only. `lights full` / `hazard` / `off` / `auto`. `hazard on`: all six ambers flash together |
| Handlebar | Each brake sensor: reds dim with its magnet near, full when the magnet moves away (`BRAKE_ON_MAGNET_FAR`). Left: all three left ambers blink together; left again: off; left then right: switches; leave it: off after 20 s. Hazard: all six flash, left/right ignored; hazard again: off. Without the handlebar: `press l|r|h`, `brake on|off|auto`. `state` shows each line |
| Radar | "streaming (start-up took … ms)". `state`: frames rising about 17 per second. `radar on`: a person walking toward the radar shows as a track with a positive closing speed and a growing sample count |
| Alerts | Run at the radar (above 8 km/h) from 30 m in line: one "ALERT 'B' advisory", then "URGENT 'B' started (close pass)" and continuous pulses once inside ~4 s. From 3 m to one side: one alert only. `press l`, then run in from behind or on the left: "URGENT 'L' started (turn)" and continuous left pulses; `press l` again (cancel): pulses stop |
| Helmet link | `state`: Bluetooth CONNECTED. Unplug the cable: alerts still arrive by Bluetooth. `hb off`: the helmet reports link lost after 2 s |
| Radar faults | Pull the radar from its socket: FAILED, fault code 1, retries every ~5 s, lights and heartbeats continue. Plug it back: recovers |
| Crash hazards | Temporarily add an endless loop in the lights task: reset within about 1 s, then hazards + tail. Off and on with the button: hazards stop |
| Cutoff, charging, button, sleep current | As on the helmet, with the radar and LP5569 as the loads |

## What was verified before delivery

- **1.2.0:** the alert simulation in the Alerts section. Earlier checks below are from 1.1.x.
- **Compiled with no warnings** on esp32 3.3.12 and 2.0.17. Each feature flag at 0 (including FEATURE_HANDLEBAR, and lights + handlebar off together), no link at all, minimal and bench mode also built clean on both.
- **PC unit tests** (kmd7 + radar_track):
  - the data sheet's INIT, GNFD, RESP and TDAT example bytes (11250 cm, −1.05 km/h, 18.39°, ID 23);
  - resync after garbage, false headers, bad lengths and split headers;
  - 20 000 random bytes produced no false message;
  - alert timing (3 s repeat, 400 ms minimum gap, second car), slow and receding cars ignored, TTC boundary, track timeout, ID reuse.
- **Host simulation:** the real firmware ran in simulated time against models of the MAX17048, LP5569, K-MD7 (protocol, 300 ms boot, frames, cars), pins and deep sleep, with Bluetooth off. 19 runs passed, covering:
  - normal riding, with a left car and a car straight behind;
  - a dead radar and its recovery;
  - a hung radar and its restart;
  - line noise;
  - a missing LP5569, and an LP5569 that reset itself;
  - a frozen power task;
  - no cell;
  - the console;
  - cutoff and its wake;
  - charging;
  - off;
  - the watchdog-reset hazard latch through a charging sleep and a button wake;
  - the handlebar: brakes, a 5 ms glitch ignored, all three turn LEDs blinking together and the blink rate, cancel, switch, the 20 s timeout, hazards overriding and ignoring turns, a stuck button, the hazard button clearing crash hazards, and the LED-map console commands.

  A load-rule checker ran throughout and found no violation, including no radar TX pin left high while the radar was unpowered.
- **Not done:** handlebar lines as deep-sleep wake sources (seatpost-board.md 9 lists them). The unit still wakes only on the battery button, the charger and the cutoff timer.
- **Not covered:** the Bluetooth library on real radios, real UART timing and parity errors, the LP5569 bits the available sources did not show, sleep current, and road behaviour.
