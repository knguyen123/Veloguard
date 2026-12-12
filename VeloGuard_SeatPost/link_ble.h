// =============================================================================
// link_ble.h - Bluetooth Low Energy central: finds and connects to the helmet
//
// Purpose : scan for the helmet ("VG-Helmet", advertising the Nordic UART
//           Service), connect, and write command bytes to its receive
//           characteristic. Reconnect by itself whenever the link drops.
// Owns    : the Bluetooth stack (the core's built-in BLE library), the
//           "ble" task and its transmit queue.
// Depends : config.h, log.h, health.h, app_state.h.
// Failure : begin() returns false and reports FAILED; commands then go by
//           wire only. The library's connect call blocks (on the 2.0.x board
//           package it has no timeout at all), which is why it runs in its own
//           low-priority task: the link task, heartbeats and alerts never wait
//           for it. That task is watched by heartbeat with a long limit
//           (BLE_STALE_MS), not by the hardware watchdog.
//
// Layout  : Nordic UART Service 6E400001-B5A3-F393-E0A9-E50E24DCCA9E; the
//           seat post writes without response to 6E400002-... (same UUIDs as
//           the helmet's link_ble.cpp). Pairing: cfg::HELMET_ADDRESS, if set,
//           limits the connection to one helmet.
//
// Task    : "ble", core 0, priority 2, every 50 ms when idle.
// =============================================================================
#pragma once
#include <Arduino.h>
#include "app_state.h"

namespace link_ble {

bool begin();                   // in setup(): stack, client, task
bool send(uint8_t c);           // link task: queue one byte (false = not connected or queue full)
bool connected();
app_state::BleState state();
uint32_t connections();

}  // namespace link_ble
