// =============================================================================
// link_ble.cpp - see link_ble.h for the module header
//
// Builds on both board packages: 2.0.x (Bluedroid stack) and 3.x (NimBLE stack
// on the ESP32-S3). Only stack-neutral library calls are used; the two small
// differences are marked VG_IDF5.
// =============================================================================
#include "link_ble.h"
#include "config.h"
#include "log.h"
#include "health.h"
#include "app_state.h"

#if FEATURE_LINK_BLE
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <atomic>
#endif

namespace link_ble {

#if FEATURE_LINK_BLE

static const char *TAG = "ble";
static const char *const SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";  // Nordic UART Service
static const char *const RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";  // seat post writes here

static std::atomic<bool> s_connected{false};
static std::atomic<bool> s_need_advertising{false};
static std::atomic<uint32_t> s_connections{0};
static bool s_started = false;
static char s_addr[20] = "";
static uint32_t s_last_adv_ms = 0;

// Callbacks run in the Bluetooth stack's task: push or flag, nothing more.
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *) override {
    s_connected.store(true);
    s_connections.fetch_add(1);
  }
  void onDisconnect(BLEServer *) override {
    s_connected.store(false);
    s_need_advertising.store(true);
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) override {
    const uint8_t *data = c->getData();
    const size_t len = c->getLength();
    for (size_t i = 0; data != nullptr && i < len; i++) {
      app_state::push_link_byte(data[i], app_state::SRC_BLE);  // dropped and counted if the queue is full
    }
  }
};

static ServerCallbacks s_server_cb;
static RxCallbacks s_rx_cb;

static void start_advertising(uint32_t now) {
  BLEDevice::startAdvertising();
  s_last_adv_ms = now;
  LOGI(TAG, "advertising as \"%s\"", cfg::BLE_DEVICE_NAME);
}

bool begin() {
#if VG_IDF5
  const bool ok = BLEDevice::init(cfg::BLE_DEVICE_NAME);
#else
  BLEDevice::init(cfg::BLE_DEVICE_NAME);  // returns nothing on 2.0.x
  const bool ok = BLEDevice::getInitialized();
#endif
  BLEServer *server = ok ? BLEDevice::createServer() : nullptr;
  if (server == nullptr) {
    health::set_state(health::MOD_LINK_BLE, health::ST_FAILED);
    health::error(health::MOD_LINK_BLE, "Bluetooth stack did not start");
    return false;
  }
  server->setCallbacks(&s_server_cb);
#if VG_IDF5
  server->advertiseOnDisconnect(false);  // the link task restarts it (callbacks stay minimal)
#endif
  BLEService *service = server->createService(BLEUUID(SERVICE_UUID));
  BLECharacteristic *rx = (service != nullptr)
                            ? service->createCharacteristic(BLEUUID(RX_UUID), BLECharacteristic::PROPERTY_WRITE
                                                                                 | BLECharacteristic::PROPERTY_WRITE_NR)
                            : nullptr;
  if (rx == nullptr) {
    health::set_state(health::MOD_LINK_BLE, health::ST_FAILED);
    health::error(health::MOD_LINK_BLE, "could not create the UART service");
    return false;
  }
  rx->setCallbacks(&s_rx_cb);
  service->start();

  // The 128-bit service UUID (18 bytes) and the name (11 bytes) plus flags
  // (3 bytes) do not fit one 31-byte advertising packet, so the name goes in
  // the scan response. Flags 0x06 = general discoverable, no classic Bluetooth
  // (Bluetooth Core Specification Supplement, Part A, 1.3).
  // VERIFY: the seat post finds "VG-Helmet" (it must scan actively to see the
  // name) or matches on the service UUID, on both board packages.
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  BLEAdvertisementData adv_data;
  adv_data.setFlags(0x06);
  adv_data.setCompleteServices(BLEUUID(SERVICE_UUID));
  BLEAdvertisementData scan_data;
  scan_data.setName(cfg::BLE_DEVICE_NAME);
  adv->setAdvertisementData(adv_data);
  adv->setScanResponseData(scan_data);
  start_advertising(millis());
  // Put this in the seat post's HELMET_ADDRESS to pair it with this helmet only.
  strlcpy(s_addr, BLEDevice::getAddress().toString().c_str(), sizeof(s_addr));
  LOGI(TAG, "this helmet's Bluetooth address: %s (type 'ble' to print it again)", s_addr);
  s_started = true;
  health::set_state(health::MOD_LINK_BLE, health::ST_OK);
  return true;
}

void service(uint32_t now_ms) {
  if (!s_started) {
    return;
  }
  if (s_connected.load()) {
    s_need_advertising.store(false);
    return;
  }
  // After a disconnect, and as a safety net every LINK_ADV_KICK_MS while no
  // one is connected (re-issuing start is harmless).
  if (s_need_advertising.exchange(false) || (now_ms - s_last_adv_ms) >= cfg::LINK_ADV_KICK_MS) {
    start_advertising(now_ms);
  }
}

bool connected() {
  return s_connected.load();
}

uint32_t connections() {
  return s_connections.load();
}

void end() {
  if (!s_started) {
    return;
  }
  s_started = false;
  BLEDevice::deinit(false);  // radio off; the chip is about to sleep and reboot on wake
  s_connected.store(false);
  LOGI(TAG, "Bluetooth off");
}

const char *address() { return s_addr; }

#else  // FEATURE_LINK_BLE == 0

bool begin() {
  health::set_state(health::MOD_LINK_BLE, health::ST_DISABLED);
  return false;
}
void service(uint32_t) {}
bool connected() { return false; }
uint32_t connections() { return 0; }
const char *address() { return ""; }
void end() {}

#endif

}  // namespace link_ble
