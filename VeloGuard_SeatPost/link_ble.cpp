// =============================================================================
// link_ble.cpp - see link_ble.h for the module header
//
// Builds on both board packages: 2.0.x (Bluedroid stack) and 3.x (NimBLE stack
// on the ESP32-S3). The differences (address handling, connect timeout,
// return types) are marked VG_IDF5.
//
// States: SCANNING -> (helmet seen) -> CONNECTING -> CONNECTED -> (drop) ->
// SCANNING. Library callbacks only push to a queue or set a flag.
// =============================================================================
#include "link_ble.h"
#include "config.h"
#include "log.h"
#include "health.h"
#include "app_state.h"
#include <atomic>

#if FEATURE_LINK_BLE
#include <BLEDevice.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#endif

namespace link_ble {

using app_state::BleState;

#if FEATURE_LINK_BLE

static const char *TAG = "ble";
static const char *const SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";  // Nordic UART Service
static const char *const RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";  // helmet's receive characteristic

struct Candidate {
  uint8_t addr[6];
  uint8_t type;
  int8_t rssi;
  char name[24];  // as advertised; empty if this packet carried no name
};

static std::atomic<uint8_t> s_state{app_state::BLE_OFF};
static std::atomic<uint32_t> s_connections{0};
static std::atomic<bool> s_dropped_flag{false};
static std::atomic<bool> s_scan_done{false};
static QueueHandle_t s_tx_q = nullptr;
static QueueHandle_t s_cand_q = nullptr;  // depth 1, overwritten: the latest helmet seen
static BLEUUID *s_service_uuid = nullptr;
static BLEUUID *s_rx_uuid = nullptr;
static BLEScan *s_scan = nullptr;
static BLEClient *s_client = nullptr;
static BLERemoteCharacteristic *s_rx = nullptr;
static Candidate s_cand;
static bool s_scanning = false;
static uint32_t s_scan_started_ms = 0, s_next_scan_ms = 0;
static bool s_ended = false;

static bool address_allowed(BLEAddress &a);  // defined below

// ---- Library callbacks (Bluetooth stack task): push or flag only -----------
class ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveServiceUUID() || !dev.isAdvertisingService(*s_service_uuid)) {
      return;
    }
    Candidate c;
    BLEAddress a = dev.getAddress();
#if VG_IDF5
    memcpy(c.addr, a.getNative(), 6);
#else
    memcpy(c.addr, *a.getNative(), 6);
#endif
    // With HELMET_ADDRESS set, other devices that use the same service (common
    // in a car park) must not even reach the queue: they would overwrite the
    // helmet and keep stopping the scan.
    if (!address_allowed(a)) {
      return;
    }
    c.type = (uint8_t)dev.getAddressType();
    c.rssi = (int8_t)dev.getRSSI();
    c.name[0] = '\0';
    if (dev.haveName()) {
      strlcpy(c.name, dev.getName().c_str(), sizeof(c.name));
    }
    xQueueOverwrite(s_cand_q, &c);
  }
};

class ClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient *) override {}
  void onDisconnect(BLEClient *) override { s_dropped_flag.store(true); }
};

static ScanCallbacks s_scan_cb;
static ClientCallbacks s_client_cb;

static void on_scan_done(BLEScanResults) { s_scan_done.store(true); }

// ---- Task steps ------------------------------------------------------------------
static void set_state(BleState st) { s_state.store(st); }

// Rebuild the library address object from the saved bytes. Both packages keep
// the raw bytes behind getNative(), so copying them back is exact.
#if VG_IDF5
static BLEAddress make_address(const Candidate &c) {
  BLEAddress a;
  memcpy(a.getNative(), c.addr, 6);
  return a;
}
#else
static BLEAddress make_address(const Candidate &c) {
  uint8_t raw[6];
  memcpy(raw, c.addr, 6);
  return BLEAddress(raw);
}
#endif

static bool address_allowed(BLEAddress &a) {
  if (cfg::HELMET_ADDRESS[0] == '\0') {
    return true;  // no pairing set: any helmet advertising the service
  }
  return strcasecmp(a.toString().c_str(), cfg::HELMET_ADDRESS) == 0;
}

static void stop_scan() {
  if (s_scanning) {
    s_scan->stop();
    s_scanning = false;
  }
  s_scan->clearResults();  // the library keeps every device it saw
}

static void scan_step(uint32_t now) {
  if (xQueueReceive(s_cand_q, &s_cand, 0) == pdTRUE) {
    stop_scan();
    BLEAddress a = make_address(s_cand);
    if (!address_allowed(a)) {
      LOGI(TAG, "ignoring %s (not the paired helmet)", a.toString().c_str());
      s_next_scan_ms = now;
      return;
    }
    LOGI(TAG, "found a device with the helmet service at %s (address type %u, %d dBm, name \"%s\"), connecting",
         a.toString().c_str(), (unsigned)s_cand.type, (int)s_cand.rssi,
         s_cand.name[0] ? s_cand.name : "not in this packet");
    set_state(app_state::BLE_CONNECTING);
    return;
  }
  if (s_scan_done.exchange(false) && s_scanning) {
    s_scanning = false;
    s_scan->clearResults();
    s_next_scan_ms = now + cfg::BLE_RETRY_MS;
  }
  // Safety net: some library versions do not call back after a stop.
  if (s_scanning && (now - s_scan_started_ms) > cfg::BLE_SCAN_SECONDS * 1000 + 2000) {
    s_scanning = false;
  }
  if (!s_scanning && (int32_t)(now - s_next_scan_ms) >= 0) {
    xQueueReset(s_cand_q);
    s_scan_done.store(false);
    s_scanning = s_scan->start(cfg::BLE_SCAN_SECONDS, on_scan_done, false);
    s_scan_started_ms = now;
    if (!s_scanning) {
      s_next_scan_ms = now + cfg::BLE_RETRY_MS;
      LOGW(TAG, "scan did not start");
    }
  }
}

static void connect_step() {
  BLEAddress a = make_address(s_cand);
  s_dropped_flag.store(false);
  // Blocks this task until connected or failed (3.x: BLE_CONNECT_TIMEOUT_MS;
  // 2.0.x: the stack's own timeout). Heartbeat limit: BLE_STALE_MS.
#if VG_IDF5
  bool ok = s_client->connect(a, s_cand.type, cfg::BLE_CONNECT_TIMEOUT_MS);
#else
  bool ok = s_client->connect(a, (esp_ble_addr_type_t)s_cand.type);
#endif
  health::beat(health::MOD_LINK_BLE);
  const uint32_t now = millis();
  BLERemoteService *svc = ok ? s_client->getService(*s_service_uuid) : nullptr;
  s_rx = (svc != nullptr) ? svc->getCharacteristic(*s_rx_uuid) : nullptr;
  if (s_rx == nullptr || !(s_rx->canWriteNoResponse() || s_rx->canWrite())) {
    LOGW(TAG, "%s", ok ? "connected, but the helmet's UART service is missing" : "connect failed");
    if (ok) {
      s_client->disconnect();
    }
    s_rx = nullptr;
    s_next_scan_ms = now + cfg::BLE_RETRY_MS;
    set_state(app_state::BLE_SCANNING);
    return;
  }
  s_connections.fetch_add(1);
  xQueueReset(s_tx_q);  // nothing stale from before the connection
  set_state(app_state::BLE_CONNECTED);
  LOGI(TAG, "connected to the helmet (connection #%lu)", (unsigned long)s_connections.load());
}

static void write_byte(uint8_t b) {
  if (s_rx == nullptr) {
    return;
  }
#if VG_IDF5
  if (!s_rx->writeValue(&b, 1, false)) {
    LOGD(TAG, "write failed");
  }
#else
  s_rx->writeValue(&b, 1, false);  // returns nothing on 2.0.x
#endif
}

static void connected_step(uint32_t now) {
  if (s_dropped_flag.exchange(false) || !s_client->isConnected()) {
    LOGW(TAG, "helmet disconnected, scanning again");
    s_rx = nullptr;
    s_next_scan_ms = now;
    set_state(app_state::BLE_SCANNING);
    return;
  }
  uint8_t b;
  while (xQueueReceive(s_tx_q, &b, 0) == pdTRUE) {
    write_byte(b);
  }
}

static void end() {
  s_ended = true;
  if (s_state.load() == app_state::BLE_CONNECTED) {
    s_client->disconnect();
  }
  stop_scan();
  set_state(app_state::BLE_OFF);
  BLEDevice::deinit(false);  // radio off; the chip is about to sleep and reboot on wake
  LOGI(TAG, "Bluetooth off");
}

static void task(void *) {
  s_next_scan_ms = millis();
  set_state(app_state::BLE_SCANNING);
  for (;;) {
    // Connected: sleep on the transmit queue, so a byte goes out the moment
    // the link task queues it. Otherwise a plain 50 ms pause.
    if (s_state.load() == app_state::BLE_CONNECTED) {
      uint8_t b;
      if (xQueueReceive(s_tx_q, &b, pdMS_TO_TICKS(cfg::BLE_PERIOD_MS)) == pdTRUE) {
        write_byte(b);
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(cfg::BLE_PERIOD_MS));
    }
    health::beat(health::MOD_LINK_BLE);
    const uint32_t now = millis();
    if (app_state::shutdown_requested() != app_state::SHUT_NONE) {
      if (!s_ended) {
        end();
      }
      app_state::ack_shutdown(app_state::ACK_LINK);
      continue;
    }
    switch (s_state.load()) {
      case app_state::BLE_SCANNING:   scan_step(now); break;
      case app_state::BLE_CONNECTING: connect_step(); break;
      case app_state::BLE_CONNECTED:  connected_step(now); break;
      default: break;
    }
  }
}

bool begin() {
  s_tx_q = xQueueCreate(cfg::BLE_TX_QUEUE_DEPTH, sizeof(uint8_t));
  s_cand_q = xQueueCreate(1, sizeof(Candidate));
  s_service_uuid = new BLEUUID(SERVICE_UUID);  // in setup(): the only allocations here
  s_rx_uuid = new BLEUUID(RX_UUID);
  // init() returns bool on some 3.x versions and nothing on 2.0.x and early
  // 3.3.x (3.3.4); getInitialized() exists on all of them.
  (void)BLEDevice::init(cfg::BLE_DEVICE_NAME);
  const bool ok = BLEDevice::getInitialized();
  s_scan = ok ? BLEDevice::getScan() : nullptr;
  s_client = ok ? BLEDevice::createClient() : nullptr;
  if (s_tx_q == nullptr || s_cand_q == nullptr || s_scan == nullptr || s_client == nullptr) {
    health::set_state(health::MOD_LINK_BLE, health::ST_FAILED);
    health::error(health::MOD_LINK_BLE, "Bluetooth stack did not start");
    return false;
  }
  s_client->setClientCallbacks(&s_client_cb);
  s_scan->setAdvertisedDeviceCallbacks(&s_scan_cb, false);
  s_scan->setActiveScan(true);  // also asks for the scan response (the helmet's name lives there)
  s_scan->setInterval(100);
  s_scan->setWindow(99);
  app_state::expect_shutdown_ack(app_state::ACK_LINK);
  TaskHandle_t handle = nullptr;
  if (xTaskCreatePinnedToCore(task, "ble", cfg::BLE_STACK_BYTES, nullptr, cfg::BLE_PRIORITY, &handle,
                              cfg::BLE_CORE) != pdPASS) {
    health::set_state(health::MOD_LINK_BLE, health::ST_FAILED);
    health::error(health::MOD_LINK_BLE, "task create failed");
    return false;
  }
  app_state::register_task("ble", handle);
  health::expect_heartbeat(health::MOD_LINK_BLE, cfg::BLE_STALE_MS);
  health::set_state(health::MOD_LINK_BLE, health::ST_OK);
  LOGI(TAG, "looking for %s%s%s", cfg::HELMET_NAME, cfg::HELMET_ADDRESS[0] ? " at " : " (any address)",
       cfg::HELMET_ADDRESS);
  return true;
}

bool send(uint8_t c) {
  return s_state.load() == app_state::BLE_CONNECTED && xQueueSend(s_tx_q, &c, 0) == pdTRUE;
}

bool connected() { return s_state.load() == app_state::BLE_CONNECTED; }
BleState state() { return (BleState)s_state.load(); }
uint32_t connections() { return s_connections.load(); }

#else  // FEATURE_LINK_BLE == 0

bool begin() {
  health::set_state(health::MOD_LINK_BLE, health::ST_DISABLED);
  return false;
}
bool send(uint8_t) { return false; }
bool connected() { return false; }
BleState state() { return app_state::BLE_OFF; }
uint32_t connections() { return 0; }

#endif

}  // namespace link_ble
