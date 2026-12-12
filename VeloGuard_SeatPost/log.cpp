// =============================================================================
// log.cpp - see log.h for the module header
// =============================================================================
#include "log.h"
#include "config.h"
#include <atomic>
#include <stdarg.h>

namespace vglog {

struct Record {
  uint32_t ms;
  uint8_t level;
  char tag[8];
  char text[cfg::LOG_LINE_MAX];
};

static QueueHandle_t s_queue = nullptr;
static std::atomic<uint32_t> s_dropped{0};
static char s_out[cfg::LOG_LINE_MAX + 32];  // supervisor task only

// True when a terminal has the port open. Writes return 0 otherwise, so there
// is no point popping records that would be thrown away.
// VERIFY: with your terminal program, reset the board, wait 5 s, then open the
// port: the boot log must still appear. (The terminal has to assert DTR; the
// Arduino IDE serial monitor does.)
static bool host_connected() {
  return (bool)Serial;
}

// Write only as many bytes as the USB transmit buffer has room for. On the
// 2.0.x board package, Serial.write() ignores the zero timeout and spins until
// the host reads, which would freeze the supervisor if the terminal stops
// reading. Waiting here yields (vTaskDelay) and gives up after
// LOG_LINE_WRITE_MAX_MS; the rest of the line is dropped and counted.
static void emit(const char *buf, size_t len) {
  const uint32_t start = millis();
  size_t sent = 0;
  while (sent < len && host_connected()) {
    const int room = Serial.availableForWrite();
    if (room > 0) {
      const size_t chunk = min(len - sent, (size_t)room);
      const size_t n = Serial.write((const uint8_t *)buf + sent, chunk);
      sent += n;
      if (n == chunk) {
        continue;
      }
    }
    if ((millis() - start) >= cfg::LOG_LINE_WRITE_MAX_MS) {
      break;
    }
    vTaskDelay(1);  // let the USB task send what is queued
  }
  if (sent < len) {
    s_dropped.fetch_add(1);
  }
}

bool begin() {
  Serial.begin(cfg::USB_BAUD);
  // Exists on both USB classes (USBCDC and HWCDC) in 2.0.x and 3.x. 0 = never
  // wait for the internal lock. (emit() also never writes more than fits.)
  Serial.setTxTimeoutMs(0);
  s_queue = xQueueCreate(cfg::LOG_QUEUE_DEPTH, sizeof(Record));
  return s_queue != nullptr;
}

void write(Level level, const char *tag, const char *fmt, ...) {
  if (level > cfg::LOG_LEVEL || s_queue == nullptr) {
    return;
  }
  if (xPortInIsrContext()) {  // formatting is too slow for an interrupt handler
    s_dropped.fetch_add(1);
    return;
  }
  Record r;
  r.ms = millis();
  r.level = level;
  strlcpy(r.tag, tag, sizeof(r.tag));
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(r.text, sizeof(r.text), fmt, ap);
  va_end(ap);
  if (xQueueSend(s_queue, &r, 0) != pdTRUE) {  // zero wait: never block the caller
    s_dropped.fetch_add(1);
  }
}

bool drain_one(TickType_t wait_ticks) {
  if (s_queue == nullptr || !host_connected()) {
    vTaskDelay(wait_ticks);  // still yield for the same time, so the caller's timing holds
    return false;
  }
  Record r;
  if (xQueueReceive(s_queue, &r, wait_ticks) != pdTRUE) {
    return false;
  }
  static const char LEVEL_CHAR[] = {'E', 'W', 'I', 'D'};
  int n = snprintf(s_out, sizeof(s_out), "[%5lu.%03lu] %c %-7s %s\r\n",
                   (unsigned long)(r.ms / 1000), (unsigned long)(r.ms % 1000),
                   LEVEL_CHAR[r.level & 3], r.tag, r.text);
  if (n > 0) {
    emit(s_out, min((size_t)n, sizeof(s_out) - 1));
  }
  return true;
}

void flush(uint32_t max_ms) {
  const uint32_t start = millis();
  while (s_queue != nullptr && host_connected() && uxQueueMessagesWaiting(s_queue) > 0
         && (millis() - start) < max_ms) {
    drain_one(0);
  }
}

void direct(const char *fmt, ...) {
  if (!host_connected()) {
    return;
  }
  static char buf[cfg::LOG_LINE_MAX + 32];  // supervisor task only
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n > 0) {
    emit(buf, min((size_t)n, sizeof(buf) - 1));
  }
}

uint32_t dropped() {
  return s_dropped.load();
}

void wait_drained(uint32_t max_ms) {
  const uint32_t start = millis();
  while (s_queue != nullptr && host_connected() && uxQueueMessagesWaiting(s_queue) > 0
         && (millis() - start) < max_ms) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

}  // namespace vglog
