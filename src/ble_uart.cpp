#include "ble_uart.hpp"
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// (Optional) bring in your ENABLE_SERIAL flag; if you don't have it just set BLE_DEBUG 1/0 below.
#include "types.hpp"

#ifndef BLE_DEBUG
  #if defined(ENABLE_SERIAL)
    #define BLE_DEBUG (ENABLE_SERIAL)
  #else
    #define BLE_DEBUG 1
  #endif
#endif

#if BLE_DEBUG
  #define BLE_LOG(...)   do { Serial.printf(__VA_ARGS__); } while(0)
#else
  #define BLE_LOG(...)   do {} while(0)
#endif

// ---- Nordic UART Service UUIDs ----
static const char* NUS_UUID_SERVICE =   "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* NUS_UUID_RX_CHAR =   "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"; // Write
static const char* NUS_UUID_TX_CHAR =   "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"; // Notify/Indicate

static NimBLEServer*         sServer = nullptr;
static NimBLECharacteristic* sTxChar = nullptr;
static NimBLECharacteristic* sRxChar = nullptr;

// Semaphore we use to wait for an indication ACK from the central
static SemaphoreHandle_t     sAckSem = nullptr;

// Whether we try to send as indications (ACKed). We’ll auto-fallback to notifications.
static volatile bool         sUseIndications = true;

// iOS typically negotiates MTU=185 -> payload 182 bytes; Android often stays at 23 -> 20 bytes
static const size_t kMaxSafePayload = 182;

// Indication timeout (how long we wait for ACK before giving up/falling back), in ms
#ifndef BLE_INDICATE_TIMEOUT_MS
  #define BLE_INDICATE_TIMEOUT_MS 900
#endif

// Pacing between notification chunks (when not using indications)
#ifndef BLE_NOTIFY_PACE_MS
  #define BLE_NOTIFY_PACE_MS 40
#endif

static inline uint16_t negotiatedMTU() {
  // Your NimBLE variant exposes a zero-arg MTU getter
  uint16_t m = NimBLEDevice::getMTU();
  if (m < 23) m = 23;
  return m;
}
static inline size_t currentPayloadCap() {
  // ATT payload = MTU - 3
  uint16_t m = negotiatedMTU();
  size_t cap = (m > 3) ? (m - 3) : 20;
  if (cap > kMaxSafePayload) cap = kMaxSafePayload;
  return cap;
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s) {
    (void)s;
    sUseIndications = true; // try indications first each connection
    BLE_LOG("[BLE ] connected: MTU=%u payloadCap=%u (trying INDICATE first)\n",
            negotiatedMTU(), (unsigned)currentPayloadCap());
  }
  // Some NimBLE builds also have this overload; keep for compatibility.
  void onConnect(NimBLEServer* s, ble_gap_conn_desc* d) {
    (void)s; (void)d;
    sUseIndications = true;
    BLE_LOG("[BLE ] connected: MTU=%u payloadCap=%u (trying INDICATE first)\n",
            negotiatedMTU(), (unsigned)currentPayloadCap());
  }
  void onDisconnect(NimBLEServer* s) {
    (void)s;
    BLE_LOG("[BLE ] disconnected; advertising…\n");
    sUseIndications = true;
    NimBLEDevice::startAdvertising();
  }
};

// NOTE: Your NimBLE has onStatus with (char*, int status, int code) and no Status enum.
// Treat code==0 as success (ACK for an indication).
class TxCallbacks : public NimBLECharacteristicCallbacks {
  void onStatus(NimBLECharacteristic* ch, int status, int code) {
    (void)ch;
    // status is unused in this variant; code==0 indicates success.
    if (code == 0) {
      if (sAckSem) xSemaphoreGive(sAckSem);
      BLE_LOG("[BLE ] onStatus: ACK (code=%d)\n", code);
    } else {
      BLE_LOG("[BLE ] onStatus: code=%d (non-zero)\n", code);
    }
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* ch) {
    (void)ch; // hook for future RX commands
  }
};

bool bleInit(const char* deviceName) {
  NimBLEDevice::init(deviceName);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(185); // preferred; central must still negotiate

  if (!sAckSem) sAckSem = xSemaphoreCreateBinary();

  sServer = NimBLEDevice::createServer();
  sServer->setCallbacks(new ServerCallbacks());

  NimBLEService* svc = sServer->createService(NUS_UUID_SERVICE);

  // TX: Allow both NOTIFY and INDICATE; we’ll choose at runtime
  sTxChar = svc->createCharacteristic(NUS_UUID_TX_CHAR,
                                      NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::INDICATE);
  sTxChar->setCallbacks(new TxCallbacks());

  // RX: optional
  sRxChar = svc->createCharacteristic(NUS_UUID_RX_CHAR,
                                      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  sRxChar->setCallbacks(new RxCallbacks());

  svc->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  adv->addServiceUUID(svc->getUUID());
  adv->start();
  BLE_LOG("[BLE ] advertising\n");
  return true;
}

bool bleIsConnected() {
  return sServer && (sServer->getConnectedCount() > 0);
}

bool bleTxReady() {
  return bleIsConnected() && (sTxChar != nullptr);
}

// ---- sending helpers ----

static bool sendChunk_indication(const uint8_t* data, size_t n, size_t idx, size_t total) {
  if (!bleTxReady()) return false;

  sTxChar->setValue(data, n);

  // Drain any stale ACK
  if (sAckSem) while (xSemaphoreTake(sAckSem, 0) == pdTRUE) {}

  BLE_LOG("[BLE ] TX[%u/%u] INDICATE n=%u (cap=%u)\n",
          (unsigned)idx, (unsigned)total, (unsigned)n, (unsigned)currentPayloadCap());

  // NimBLE’s notify(false) = INDICATE in this API family.
  sTxChar->notify(false);

  if (!sAckSem) {
    vTaskDelay(pdMS_TO_TICKS(BLE_INDICATE_TIMEOUT_MS));
    return true;
  }

  uint32_t t0 = millis();
  if (xSemaphoreTake(sAckSem, pdMS_TO_TICKS(BLE_INDICATE_TIMEOUT_MS)) == pdTRUE) {
    BLE_LOG("[BLE ]   ACK after %lu ms\n", (unsigned long)(millis() - t0));
    return true;
  }

  BLE_LOG("[BLE ]   INDICATE timeout after %lu ms (no ACK)\n",
          (unsigned long)(millis() - t0));
  return false;
}

static bool sendChunk_notify(const uint8_t* data, size_t n, size_t idx, size_t total) {
  if (!bleTxReady()) return false;

  sTxChar->setValue(data, n);
  BLE_LOG("[BLE ] TX[%u/%u] NOTIFY   n=%u (cap=%u)\n",
          (unsigned)idx, (unsigned)total, (unsigned)n, (unsigned)currentPayloadCap());
  // NimBLE’s notify(true) = NOTIFY
  sTxChar->notify(true);
  vTaskDelay(pdMS_TO_TICKS(BLE_NOTIFY_PACE_MS));
  return true;
}

void bleLogBuf(const uint8_t* data, size_t len) {
  if (!data || len == 0) return;
  if (!bleTxReady()) {
    BLE_LOG("[BLE ] TX skipped (not ready)\n");
    return;
  }

  const size_t cap = currentPayloadCap(); // 20 if MTU=23
  size_t totalChunks = (len + cap - 1) / cap;
  BLE_LOG("[BLE ] TX msg len=%u  chunks=%u  MTU=%u  cap=%u  mode=%s\n",
          (unsigned)len, (unsigned)totalChunks, (unsigned)negotiatedMTU(),
          (unsigned)cap, sUseIndications ? "INDICATE" : "NOTIFY");

  size_t idx = 1;
  while (len && bleIsConnected()) {
    size_t n = (len > cap) ? cap : len;

    bool ok = false;
    if (sUseIndications) {
      ok = sendChunk_indication(data, n, idx, totalChunks);
      if (!ok) {
        BLE_LOG("[BLE ] switching to NOTIFY fallback (central likely didn't enable indications)\n");
        sUseIndications = false;
        ok = sendChunk_notify(data, n, idx, totalChunks);
      }
    } else {
      ok = sendChunk_notify(data, n, idx, totalChunks);
    }

    if (!ok) {
      BLE_LOG("[BLE ] TX abort (chunk failed)\n");
      return;
    }

    data += n; len -= n; idx++;
  }
}

void bleLog(const char* cstr) {
  if (!cstr) return;
  bleLogBuf(reinterpret_cast<const uint8_t*>(cstr), strlen(cstr));
}

void bleLogPrintf(const char* fmt, ...) {
  if (!bleTxReady() || !fmt) return;
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  size_t len = (n < (int)sizeof(buf)) ? (size_t)n : sizeof(buf);
  bleLogBuf(reinterpret_cast<const uint8_t*>(buf), len);
}
