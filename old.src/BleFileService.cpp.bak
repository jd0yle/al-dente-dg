#include <Arduino.h>
#include "BleFileService.h"
#include "Config.h"
#include "Storage.h"
#include "Recorder.h"
#include "Sensors.h"
#include "Led.h"
#include "Log.h"

#include <NimBLEDevice.h>
#include <ArduinoJson.h>

// Forward declaration for CRC32 (defined elsewhere in your project)
extern uint32_t crc32_update(uint32_t crc, const uint8_t* data, size_t len);

// Singleton pointer for the BLE log sink
BleFileService* BleFileService::self_ = nullptr;

// -------------------- Local callbacks --------------------

struct _DataCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic* chr, ble_gap_conn_desc* desc, uint16_t subValue) override {
    LOGF("onSubscribe: conn=%u value=0x%04X subs=%u\n",
         desc ? desc->conn_handle : 0xFFFF, subValue, chr->getSubscribedCount());
  }
};

struct _MetaCallbacks : public NimBLECharacteristicCallbacks {
  BleFileService* self;
  explicit _MetaCallbacks(BleFileService* s) : self(s) {}
  void onRead(NimBLECharacteristic* /*chr*/) override {
    self->updateMeta(); // serve fresh meta on read
    LOGLN("META onRead served fresh size");
  }
};

struct _CtrlCallbacks : public NimBLECharacteristicCallbacks {
  BleFileService* self;
  explicit _CtrlCallbacks(BleFileService* s) : self(s) {}

  void onWrite(NimBLECharacteristic* pChr) override {
    std::string v = pChr->getValue();

    JsonDocument doc; // ArduinoJson v7
    if (deserializeJson(doc, v)) {
      LOGLN("CTRL onWrite: bad JSON");
      return;
    }
    const char* cmd = doc["cmd"] | "";
    LOGF("CTRL onWrite: %s\n", cmd);

    if (!strcmp(cmd, "START")) {
      const char* path = self->rec_.lastFileName();
      if (!self->rec_.isRecording() && path && path[0] && self->fs_.exists(path)) {
        self->xferRequested_ = true;
        LOGF("Transfer requested for %s (%u bytes)\n",
             path, (unsigned)self->fs_.fileSize(path));
      } else {
        LOGLN("No file to transfer or currently recording");
      }

    } else if (!strcmp(cmd, "ERASE_ALL")) { // legacy: only /throw_*.bin
      if (self->rec_.isRecording()) { LOGLN("ERASE_ALL ignored during recording"); return; }
      self->fs_.eraseAllThrows();
      self->rec_.setLastFileName(nullptr);
      self->updateMeta();

    } else if (!strcmp(cmd, "LIST")) {
      self->fs_.listRoot();

    } else if (!strcmp(cmd, "STATS")) {
      self->fs_.printStats(" ctrl");
      LOGF("[SPIFFS] throws=%u\n", (unsigned)self->fs_.countThrows());

    } else if (!strcmp(cmd, "ERASE_ALL_FILES")) { // nuke everything in /
      if (self->rec_.isRecording()) { LOGLN("ERASE_ALL_FILES ignored during recording"); return; }
      self->fs_.eraseAllFiles();
      self->rec_.setLastFileName(nullptr);
      self->updateMeta();

    } else if (!strcmp(cmd, "FORMAT")) { // full format
      if (self->rec_.isRecording()) { LOGLN("FORMAT ignored during recording"); return; }
      if (self->fs_.formatFS()) {
        self->rec_.setLastFileName(nullptr);
        self->updateMeta();
      }
    }
  }
};

// -------------------- Public API --------------------

void BleFileService::begin() {
  NimBLEDevice::init("DI");
  NimBLEDevice::setDeviceName("DI");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(185); // Windows/WebBT-friendly

  auto* server  = NimBLEDevice::createServer();
  auto* service = server->createService(SVC_UUID);

  meta_ = service->createCharacteristic(META_UUID, NIMBLE_PROPERTY::READ);
  data_ = service->createCharacteristic(DATA_UUID, NIMBLE_PROPERTY::NOTIFY);
  ctrl_ = service->createCharacteristic(CTRL_UUID, NIMBLE_PROPERTY::WRITE);
  log_  = service->createCharacteristic(LOG_UUID,  NIMBLE_PROPERTY::NOTIFY); // logs

  meta_->setCallbacks(new _MetaCallbacks(this));
  data_->setCallbacks(new _DataCallbacks());
  ctrl_->setCallbacks(new _CtrlCallbacks(this));

  service->start();

  NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData advData;
  advData.setFlags(0x06);
  advData.setName("DI");
  adv->setAdvertisementData(advData);
  adv->addServiceUUID(NimBLEUUID(SVC_UUID));
  adv->setScanResponse(false);
  adv->setMinInterval(160); // 100 ms
  adv->setMaxInterval(240); // 150 ms
  adv->start();

  // Register BLE log sink so LOGF/LOGLN mirror to this characteristic
  self_ = this;
  log_attach(&BleFileService::bleLogSink_);

  updateMeta(); // preload meta with current file/size
}

void BleFileService::tick() {
  if (xferRequested_) {
    updateMeta();
    delay(50); // tiny grace for CCCD on some stacks
    streamLatestFile();
    xferRequested_ = false;
  }
}

void BleFileService::updateMeta() {
  if (!meta_) return;
  char out[512];
  buildMetaJson(out, sizeof(out));
  meta_->setValue((uint8_t*)out, strlen(out));
}

// -------------------- Private helpers --------------------

void BleFileService::buildMetaJson(char* out, size_t outlen) {
  uint32_t fsize = 0;
  const char* fname = rec_.lastFileName();
  if (fname && fname[0] && fs_.exists(fname)) {
    fsize = (uint32_t)fs_.fileSize(fname);
  }

  JsonDocument doc;
  doc["fw"]    = FW_NAME;
  doc["ver"]   = FW_VER;
  doc["fs_hz"] = (int)FS_HZ;

  auto ranges  = doc["ranges"].to<JsonObject>();
  ranges["accel_g"]   = 16;
  ranges["gyro_dps"]  = 2000;

  doc["mag_hz"] = (int)(FS_HZ / MAG_RATE_DIV);
  doc["file"]   = fname ? fname : "";
  doc["size"]   = (int)fsize;

  auto cal = doc["cal"].to<JsonObject>();
  cal["gyro_bias"] = true;
  cal["mag_quick"] = sens_.magQuickCalibrated(); // <- matches your API

  serializeJson(doc, out, outlen);
}

void BleFileService::streamLatestFile() {
  const char* path = rec_.lastFileName();
  if (!path || !path[0] || !fs_.exists(path)) { LOGLN("No file exists to stream"); return; }

  // Wait for CCCD
  uint32_t t0 = millis();
  while (data_->getSubscribedCount() == 0 && millis() - t0 < 1000) delay(10);
  if (data_->getSubscribedCount() == 0) { LOGLN("No subscribers on DATA char; aborting stream"); return; }
  delay(150); // grace for Web Bluetooth

  File f = fs_.openForRead(path);
  if (!f) { LOGLN("Open file failed"); return; }

  Led::green();

  uint32_t latestCRC32 = 0;
  uint8_t  buf[CHUNK_MAX];
  size_t   total  = 0;
  size_t   chunks = 0;

  LOGLN("Streaming begin…");
  while (f.available()) {
    size_t rd = f.read(buf, sizeof(buf));
    latestCRC32 = crc32_update(latestCRC32, buf, rd);

    data_->setValue(buf, rd);
    data_->notify();                 // NimBLE notify() returns void here
    total  += rd;
    chunks += 1;

    // gentle pacing for Web Bluetooth stacks
    delay(BLE_BASE_DELAY_MS);
    if ((chunks % BLE_YIELD_EVERY) == 0) delay(BLE_YIELD_MS);
  }
  f.close();

  // CRC32 trailer (LE)
  uint8_t c[4] = {
    (uint8_t)(latestCRC32 & 0xFF),
    (uint8_t)((latestCRC32 >> 8) & 0xFF),
    (uint8_t)((latestCRC32 >> 16) & 0xFF),
    (uint8_t)((latestCRC32 >> 24) & 0xFF),
  };
  data_->setValue(c, 4);
  data_->notify();
  delay(BLE_YIELD_MS);

  LOGF("Streaming done. Sent %u bytes + CRC\n", (unsigned)total);
  Led::pink();
}

void BleFileService::notifyLog_(const char* s, size_t len) {
  if (!log_ || log_->getSubscribedCount() == 0 || !s || len == 0) return;

  // Send in small slices; keep it gentle so we don't collide with file streaming
  while (len > 0) {
    size_t n = len > 120 ? 120 : len; // small chunk for WebBT
    log_->setValue((const uint8_t*)s, n);
    log_->notify();
    s   += n;
    len -= n;
    delay(2); // tiny pacing for Windows/Chrome
  }
}

void BleFileService::bleLogSink_(const char* s, size_t len) {
  if (self_) self_->notifyLog_(s, len);
}
