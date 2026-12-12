// =============================================================================
// radar.h - radar task: K-MD7 power, start-up, streaming, alert decisions
//
// Purpose : keep the rear radar running whenever the seat post may draw
//           power, and turn each radar frame into helmet commands.
// Owns    : RADAR_EN (GPIO 11), the radar UART (UART1 on GPIO 13 TX / 14 RX,
//           driven through the ESP-IDF UART driver), the DETECTION input
//           (GPIO 12, read for the log only), the K-MD7 parser and the
//           tracker (radar_track.*).
// Depends : config.h, pins.h, log.h, health.h, app_state.h, kmd7.h,
//           radar_track.h.
// Failure : no answer to INIT within RADAR_BOOT_TIMEOUT_MS, a missing or
//           failed response, or no frame for RADAR_FRAME_TIMEOUT_MS: radar
//           off, FAILED (status LED fault code 1), retry after
//           RADAR_RETRY_BACKOFF_MS. Every wait is a deadline checked once
//           per 10 ms pass; nothing here blocks.
//
// Start-up (K-MD7 ds chapter 5): RADAR_EN high, wait RADAR_EN_SETTLE_MS, INIT
// (115200 baud) repeated until RESP; read the parameters (GRPS -> RPST); write
// only the settings that differ, one command each, then read back once; RDOT
// with TDAT + DONE so the radar streams every frame by itself.
// Power-off order (seatpost-board.md 9): finish sending, UART TX pin to a
// plain low output, then RADAR_EN low, so nothing powers the radar through
// its receive pin.
//
// Task    : "radar", core 1, priority 5, every 10 ms, hardware task watchdog.
// =============================================================================
#pragma once
#include <Arduino.h>

namespace radar {

bool begin();  // installs the UART driver and creates the task

}  // namespace radar
