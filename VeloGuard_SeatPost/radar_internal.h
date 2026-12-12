// =============================================================================
// radar_internal.h - shared between the radar module's own files only
//                    (radar.cpp: task, power, frames; radar_start.cpp: the
//                    start-up command sequence)
//
// Purpose : the state and helpers both files use.
// Owns    : nothing (declarations; the state is defined in radar.cpp).
// Depends : app_state.h, kmd7.h, driver/uart.h.
// Failure : see the .cpp files.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "app_state.h"
#include "kmd7.h"
#include "driver/uart.h"

namespace radar {

enum Step : uint8_t { S_OFF, S_SETTLE, S_INIT, S_GET_PARAMS, S_SET_PARAM, S_VERIFY, S_STREAM, S_RUNNING };

constexpr uart_port_t PORT = UART_NUM_1;

// Written only by the radar task.
struct Ctx {
  Step step;
  uint32_t step_ms;      // when the current step began
  uint32_t on_ms;        // when RADAR_EN went high
  uint32_t last_tx_ms;   // when the last command was sent
  bool waiting_resp;     // a command is waiting for its RESP
  int16_t resp;          // last RESP code, -1 = none since the last command
  bool have_rpst;
  uint8_t rpst[kmd7::RPST_LEN];
  uint8_t setting;       // index into the settings table (radar_start.cpp)
  app_state::Radar snap;
};
extern Ctx g;

// radar.cpp
void go(Step st, uint32_t now);
bool send(const char *hdr, const uint8_t *payload, uint32_t len, uint32_t now);
void fail(uint32_t now, const char *why);
void publish();
void on_streaming(uint32_t now);  // start-up finished: frames will follow

// radar_start.cpp: one step of the start-up sequence (S_SETTLE .. S_STREAM).
void start_step(uint32_t now);

}  // namespace radar
