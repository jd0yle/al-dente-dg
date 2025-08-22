#include <math.h>
#include "tasks.hpp"
#include "types.hpp"
#include "sensors.hpp"
#include "storage.hpp"
#include "led.hpp"
#include "ble_uart.hpp"


// Define shared RTOS objects here (one definition)
QueueHandle_t gEventQ = nullptr;
TaskHandle_t  gLoggerTaskHandle = nullptr;
SpscRing<ImuSample, RING_CAP> gRing;

void telemetryThread(void* pv) {
  ledReady();  // fuchsia = idle/ready
  if (ENABLE_SERIAL) {
    Serial.printf("[LOG ] core=%d — start\n", xPortGetCoreID());
    Serial.printf("[IMU ] %s on %s @ %lukHz\n",
                  gIMUName, (gIMUBus == &Wire1 ? "Wire1" : "Wire"),
                  (unsigned long)(I2C_CLOCK_HZ/1000));
    if (gMAG) {
      Serial.printf("[MAG ] %s on %s\n", gMAGName, (gMAGBus == &Wire1 ? "Wire1" : "Wire"));
    } else {
      Serial.println("[MAG ] not detected");
    }
  }

  if (ENABLE_BLE) {
    bleLogPrintf("[LOG ] core=%d — start\n", xPortGetCoreID());
    bleLogPrintf("[IMU ] %s on %s @ %lukHz\n",
                 gIMUName, (gIMUBus == &Wire1 ? "Wire1" : "Wire"),
                 (unsigned long)(I2C_CLOCK_HZ/1000));
    bleLogPrintf(gMAG ? "[MAG ] %s on %s\n" : "[MAG ] not detected\n",
                 gMAGName, (gMAGBus == &Wire1 ? "Wire1" : "Wire"));
  }


  ThresholdEvent ev;
  for (;;) {
    if (xQueueReceive(gEventQ, &ev, portMAX_DELAY) != pdTRUE) continue;
    if (ev.type != THROW_START) continue;

    if (ENABLE_SERIAL) {
      Serial.printf("[START] t=%u us  a_xy>=%.2fg || |gyro|>=%.1f°/s\n",
                    ev.t_us, ACC_START_XY_G, GYRO_START_RAD_S * RAD2DEG);
    }
    if (ENABLE_BLE) {
      bleLogPrintf("[START] t=%u us  a_xy>=%.2fg || |gyro|>=%.1f°/s\n",
                   ev.t_us, ACC_START_XY_G, GYRO_START_RAD_S * RAD2DEG);
    }

    ledThrowStart();  // cyan

    bool active = true;
    while (active) {
      ImuSample s;
      while (gRing.pop(s)) {
        if (gThrow.count < gThrow.cap) {
          gThrow.data[gThrow.count++] = s;
        } else {
          gThrow.overflowed = true;
        }
        if (ENABLE_SERIAL) {
          Serial.printf("t=%u us, a_g=(%.3f,%.3f,%.3f), w_dps=(%.1f,%.1f,%.1f), m_uT=(%.1f,%.1f,%.1f)\n",
                        s.t_us, s.ax_g, s.ay_g, s.az_g,
                        s.gx_rads*RAD2DEG, s.gy_rads*RAD2DEG, s.gz_rads*RAD2DEG,
                        s.mx_uT, s.my_uT, s.mz_uT);

        }
        // While printing samples:
        if (ENABLE_BLE && ENABLE_BLE_LOG_SAMPLES) {
          bleLogPrintf("t=%u us, a_g=(%.3f,%.3f,%.3f), w_dps=(%.1f,%.1f,%.1f), m_uT=(%.1f,%.1f,%.1f)\n",
                       s.t_us, s.ax_g, s.ay_g, s.az_g,
                       s.gx_rads*RAD2DEG, s.gy_rads*RAD2DEG, s.gz_rads*RAD2DEG,
                       s.mx_uT, s.my_uT, s.mz_uT);
        }
      }

      while (xQueueReceive(gEventQ, &ev, 0) == pdTRUE) {
        if (ev.type == THROW_END) {
          // final drain
          while (gRing.pop(s)) {
            if (gThrow.count < gThrow.cap) gThrow.data[gThrow.count++] = s;
            else gThrow.overflowed = true;
            if (ENABLE_SERIAL) {
              Serial.printf("t=%u us, a_g=(%.3f,%.3f,%.3f), w_dps=(%.1f,%.1f,%.1f), m_uT=(%.1f,%.1f,%.1f)\n",
                            s.t_us, s.ax_g, s.ay_g, s.az_g,
                            s.gx_rads*RAD2DEG, s.gy_rads*RAD2DEG, s.gz_rads*RAD2DEG,
                            s.mx_uT, s.my_uT, s.mz_uT);
            }
          }

          const float dur_s = throwDurationSeconds();
          if (ENABLE_SERIAL) {
            Serial.printf("[ END ] t=%u us  rest>%ums  samples=%u  overflow=%s  dur=%.2fs\n",
                          ev.t_us, REST_HOLD_MS, (unsigned)gThrow.count,
                          gThrow.overflowed ? "YES" : "NO", dur_s);
          }
          if (ENABLE_BLE) {
            const float dur_s = throwDurationSeconds();
                    bleLogPrintf("[END]%.2fs samples=%u    \n",
                    ev.t_us, REST_HOLD_MS, (unsigned)gThrow.count,
                    gThrow.overflowed ? "YES" : "NO", dur_s);
          }
          ledThrowEnd();  // back to fuchsia

          // Write once (applies your minimum-duration filter inside)
          const bool wrote = flushThrowToSPIFFS();
          if (wrote) {
            ledFlashFileWritten();
          } else {
            ledFlashFileNotWritten();
          }

          active = false;
          break;
        }
      }

      if (!active) break;
      ulTaskNotifyTake(pdTRUE /*clear*/, pdMS_TO_TICKS(200));
    }
  }
}
