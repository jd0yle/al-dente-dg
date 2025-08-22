#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "types.hpp"
#include "sensors.hpp"
#include "storage.hpp"
#include "tasks.hpp"
#include "led.hpp"
#include "ble_uart.hpp"


void setup() {
  Serial.begin(115200);
  delay(200);

  ledInit();
  ledBoot();   // yellow on boot

#if ENABLE_BLE
  bleInit(BLE_DEVICE_NAME);
#endif

#if ENABLE_SPIFFS_FLUSH
  ensureSpiffsMounted();   // prints stats and formats if needed
#endif

  if (!detectIMU()) {
    if (ENABLE_SERIAL) Serial.println("[ERR] IMU not found on Wire/Wire1 (0x6A/0x6B).");
    for(;;) delay(1000);
  }
  configureIMU();

  (void)detectMAG(); // optional; keep running even if not found
  configureMAG();

  const size_t cap = chooseCapacitySamples();
  if (!allocThrowBuffer(cap)) {
    if (ENABLE_SERIAL) Serial.printf("[ERR] allocThrowBuffer(%u samples) failed\n", (unsigned)cap);
  } else {
    if (ENABLE_SERIAL) {
      Serial.printf("[OK ] allocated throw buffer: %u samples (~%u bytes) in %s\n",
                    (unsigned)gThrow.cap, (unsigned)(gThrow.cap * sizeof(ImuSample)),
                    psramFound() ? "PSRAM" : "SRAM");
    }
  }

  gEventQ = xQueueCreate(32, sizeof(ThresholdEvent));
  configASSERT(gEventQ != nullptr);

  gRing.reset();

  // IMU polling on Core 1; Telemetry on Core 0
  xTaskCreatePinnedToCore(imuMonitorThread, "IMU",       4096, nullptr, 3, nullptr,           1);
  xTaskCreatePinnedToCore(telemetryThread,  "TELEMETRY", 4096, nullptr, 2, &gLoggerTaskHandle, 0);
}

void loop() {
  // Idle: all work is done in the two tasks
  delay(1000);
}
