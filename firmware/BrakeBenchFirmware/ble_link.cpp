#include "ble_link.h"

#include "board_config.h"
#include "safety_fsm.h"

#if ENABLE_BLE_LINK

#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace {
constexpr size_t kRxRingSize = 512;
uint8_t g_rx_ring[kRxRingSize];
volatile size_t g_rx_head = 0;
volatile size_t g_rx_tail = 0;
portMUX_TYPE g_rx_mux = portMUX_INITIALIZER_UNLOCKED;

BLEServer* g_server = nullptr;
BLECharacteristic* g_tx_char = nullptr;
volatile bool g_ble_connected = false;
volatile bool g_need_restart_adv = false;
volatile bool g_just_disconnected = false;
uint32_t g_disconnect_ms = 0;

void ring_push(const uint8_t* data, size_t len) {
  portENTER_CRITICAL(&g_rx_mux);
  for (size_t i = 0; i < len; ++i) {
    const size_t next = (g_rx_head + 1) % kRxRingSize;
    if (next == g_rx_tail) {
      break;  // 缓冲满则丢弃后续字节，防止覆写未读数据
    }
    g_rx_ring[g_rx_head] = data[i];
    g_rx_head = next;
  }
  portEXIT_CRITICAL(&g_rx_mux);
}

class BenchServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* /*pServer*/) override {
    g_ble_connected = true;
    g_need_restart_adv = false;
  }

  void onDisconnect(BLEServer* /*pServer*/) override {
    g_ble_connected = false;
    g_just_disconnected = true;
    g_need_restart_adv = true;
    g_disconnect_ms = millis();
  }
};

class BenchRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    if (val.length() > 0) {
      ring_push(reinterpret_cast<const uint8_t*>(val.c_str()), val.length());
    }
  }
};
}  // namespace

void ble_link_init() {
  BLEDevice::init(Config::kBleDeviceName);
  BLEDevice::setMTU(Config::kBlePreferredMtu);

  g_server = BLEDevice::createServer();
  g_server->setCallbacks(new BenchServerCallbacks());

  BLEService* service = g_server->createService(Config::kBleServiceUuid);

  g_tx_char = service->createCharacteristic(
      Config::kBleCharTxUuid,
      BLECharacteristic::PROPERTY_NOTIFY);
  g_tx_char->addDescriptor(new BLE2902());

  BLECharacteristic* rx_char = service->createCharacteristic(
      Config::kBleCharRxUuid,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx_char->setCallbacks(new BenchRxCallbacks());

  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(Config::kBleServiceUuid);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);  // 兼容快速连接间隔
  adv->setMaxPreferred(0x12);
  BLEDevice::startAdvertising();
}

void ble_link_update() {
  if (g_just_disconnected) {
    g_just_disconnected = false;
    // 无线意外断连保护：若处于已使能态，立即撤能确保安全
    if (safety_is_armed()) {
      safety_disarm("BLE_DISCONNECT");
    }
  }

  if (g_need_restart_adv && (millis() - g_disconnect_ms >= 300)) {
    g_need_restart_adv = false;
    BLEDevice::startAdvertising();
  }
}

bool ble_link_is_connected() {
  return g_ble_connected;
}

int ble_link_available() {
  portENTER_CRITICAL(&g_rx_mux);
  const size_t count = (g_rx_head + kRxRingSize - g_rx_tail) % kRxRingSize;
  portEXIT_CRITICAL(&g_rx_mux);
  return static_cast<int>(count);
}

int ble_link_read() {
  int out = -1;
  portENTER_CRITICAL(&g_rx_mux);
  if (g_rx_tail != g_rx_head) {
    out = g_rx_ring[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1) % kRxRingSize;
  }
  portEXIT_CRITICAL(&g_rx_mux);
  return out;
}

void ble_link_send(const char* data, size_t len) {
  if (!g_ble_connected || g_tx_char == nullptr || g_server == nullptr || len == 0) {
    return;
  }
  uint16_t mtu = g_server->getPeerMTU(g_server->getConnId());
  size_t chunk_max = (mtu > 23) ? static_cast<size_t>(mtu - 3) : 20;
  if (chunk_max > 240) chunk_max = 240;

  size_t offset = 0;
  while (offset < len && g_ble_connected) {
    const size_t n = (len - offset > chunk_max) ? chunk_max : (len - offset);
    g_tx_char->setValue(
        reinterpret_cast<uint8_t*>(const_cast<char*>(data + offset)), n);
    g_tx_char->notify();
    offset += n;
  }
}

#else

void ble_link_init() {}
void ble_link_update() {}
bool ble_link_is_connected() { return false; }
int ble_link_available() { return 0; }
int ble_link_read() { return -1; }
void ble_link_send(const char*, size_t) {}

#endif
