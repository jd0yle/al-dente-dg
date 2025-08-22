#include "storage.hpp"
#include <SPIFFS.h>
#include <FS.h>
#include <esp_heap_caps.h>
#include <esp32-hal-psram.h>
#include "types.hpp"
#include "ble_uart.hpp"

ThrowBuffer gThrow;  // definition

size_t chooseCapacitySamples() {
  // ~15s at 200Hz = 3000 samples; give headroom so long throws fit
  const size_t want = 4500;     // ~22.5s @ 200Hz
  const size_t sramFallback = 1500;
  if (psramFound()) return want;
  return sramFallback;
}

bool allocThrowBuffer(size_t capSamples) {
  const size_t bytes = capSamples * sizeof(ImuSample);
  void* p = nullptr;
  if (psramFound()) {
    p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  if (!p) {
    p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (!p) return false;

  gThrow.data = static_cast<ImuSample*>(p);
  gThrow.cap = capSamples;
  gThrow.count = 0;
  gThrow.overflowed = false;
  return true;
}

void freeThrowBuffer() {
  if (gThrow.data) {
    heap_caps_free(gThrow.data);
    gThrow.data = nullptr;
  }
  gThrow.cap = gThrow.count = 0;
  gThrow.overflowed = false;
}

void printSpiffsStats(const char* tag) {
#if ENABLE_SPIFFS_FLUSH
  size_t total = SPIFFS.totalBytes();
  size_t used  = SPIFFS.usedBytes();
  if (ENABLE_SERIAL) {
    Serial.printf("[FS ] %s total=%u used=%u free=%u\n",
                  tag, (unsigned)total, (unsigned)used, (unsigned)(total - used));
  }
#endif
}

bool ensureSpiffsMounted() {
#if ENABLE_SPIFFS_FLUSH
  if (SPIFFS.begin(false)) { printSpiffsStats("mounted"); return true; }
  if (ENABLE_SERIAL) Serial.println("[FS ] mount failed; formatting...");
  if (!SPIFFS.begin(true)) {
    if (ENABLE_SERIAL) Serial.println("[ERR] SPIFFS format+mount failed");
    return false;
  }
  printSpiffsStats("formatted+mounted");
  return true;
#else
  return false;
#endif
}

bool flushThrowToSPIFFS() {
#if ENABLE_SPIFFS_FLUSH
  if (!gThrow.data || gThrow.count == 0) return false;

  // Filter: require minimum duration (compare ms to ms)
  if (throwDurationMillis() < MINIMUM_THROW_DURATION_MS) return false;

  if (!ensureSpiffsMounted()) return false;

  char path[64];
  snprintf(path, sizeof(path), "%s%08lu.bin",
           FILE_PREFIX, (unsigned long)gThrow.start_us);

  const size_t bytes = gThrow.count * sizeof(ImuSample);
  size_t total = SPIFFS.totalBytes();
  size_t used  = SPIFFS.usedBytes();
  if (total == 0) {
    if (ENABLE_SERIAL) Serial.println("[ERR] SPIFFS totalBytes()=0 (no partition?)");
    return false;
  }
  if (used + bytes + 128 > total) {
    if (ENABLE_SERIAL) {
      Serial.printf("[FS ] low space: need %u, free %u -> formatting\n",
                    (unsigned)bytes, (unsigned)(total - used));
    }
    SPIFFS.format();
    if (!ensureSpiffsMounted()) return false;
  }

  File f = SPIFFS.open(path, FILE_WRITE);
  if (!f) {
    if (ENABLE_SERIAL) Serial.printf("[FS ] open('%s') failed; formatting & retry...\n", path);
    SPIFFS.format();
    if (!ensureSpiffsMounted()) return false;
    f = SPIFFS.open(path, FILE_WRITE);
  }
  if (!f) {
    if (ENABLE_SERIAL) Serial.printf("[ERR] open('%s') still failed after format\n", path);
    return false;
  }

  size_t wrote = f.write(reinterpret_cast<const uint8_t*>(gThrow.data), bytes);
  f.close();

  if (wrote != bytes) {
    if (ENABLE_SERIAL) {
      Serial.printf("[ERR] wrote %u/%u bytes to %s\n", (unsigned)wrote, (unsigned)bytes, path);
    }
    return false;
  }

  printSpiffsStats("post-write");
  if (ENABLE_SERIAL) {
    Serial.printf("[FILE] wrote %u samples (%u bytes)  dur=%.2fs  -> %s\n",
                  (unsigned)gThrow.count, (unsigned)bytes,
                  throwDurationSeconds(), path);
  }
  #if ENABLE_BLE
    bleLogPrintf("[FILE] wrote %u samples (%u bytes)  dur=%.2fs  -> %s\n",
                 (unsigned)gThrow.count, (unsigned)bytes,
                 throwDurationSeconds(), path);
  #endif
  return true;
#else
  return false;
#endif
}
