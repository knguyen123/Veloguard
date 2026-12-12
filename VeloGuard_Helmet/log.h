// =============================================================================
// log.h - tagged, leveled, non-blocking logging over native USB
//
// Purpose : let any task report what it is doing without ever waiting on USB.
// Owns    : the USB serial port (Serial) and the log queue.
// Depends : config.h.
// Failure : queue full or no laptop attached => the line is dropped and
//           counted (see dropped()); the calling task is never delayed.
//
// How it works: LOGx() formats into a fixed record and pushes it to a queue
// (zero wait). Only the supervisor (Arduino loop task) pops records and writes
// to USB, so there is exactly one writer. While no terminal is open, records
// stay queued, which keeps the boot log readable when you connect later.
//
// The namespace is "vglog" because "log" is already the C math function.
// Do not call LOGx() from an interrupt handler (it is dropped and counted).
// =============================================================================
#pragma once
#include <Arduino.h>

namespace vglog {

enum Level : uint8_t { LVL_ERROR = 0, LVL_WARN = 1, LVL_INFO = 2, LVL_DEBUG = 3 };

bool begin();  // call once, early in setup(); false if the queue could not be made

void write(Level level, const char *tag, const char *fmt, ...)
  __attribute__((format(printf, 3, 4)));

// --- supervisor task only (single USB writer) ---
bool drain_one(TickType_t wait_ticks);  // print one queued line; blocks at most wait_ticks
void flush(uint32_t max_ms);            // print everything queued, e.g. before deep sleep
void direct(const char *fmt, ...)       // immediate print for console echo and help text
  __attribute__((format(printf, 1, 2)));

uint32_t dropped();  // lines lost because the queue was full

// Any task: wait (yielding) until the supervisor has printed everything queued,
// or max_ms passed, or no terminal is attached. Used before deep sleep.
void wait_drained(uint32_t max_ms);

}  // namespace vglog

#define LOGE(tag, ...) vglog::write(vglog::LVL_ERROR, tag, __VA_ARGS__)
#define LOGW(tag, ...) vglog::write(vglog::LVL_WARN,  tag, __VA_ARGS__)
#define LOGI(tag, ...) vglog::write(vglog::LVL_INFO,  tag, __VA_ARGS__)
#define LOGD(tag, ...) vglog::write(vglog::LVL_DEBUG, tag, __VA_ARGS__)
