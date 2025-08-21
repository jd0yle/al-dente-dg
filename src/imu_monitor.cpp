#include <math.h>
#include "tasks.hpp"
#include "types.hpp"
#include "sensors.hpp"
#include "storage.hpp"

static inline float hypot2(float x, float y)        { return sqrtf(x*x + y*y); }
static inline float mag3(float x, float y, float z) { return sqrtf(x*x + y*y + z*z); }

void imuMonitorThread(void* pv) {
  enum { IDLE, ACTIVE } state = IDLE;
  bool recording = false;
  TickType_t last = xTaskGetTickCount();
  TickType_t restStartTick = 0;

  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));

    Sample s = readSample();
    float a_xy_g   = hypot2(s.ax_g, s.ay_g);
    float a_mag_g  = mag3(s.ax_g, s.ay_g, s.az_g);
    float gyro_mag = mag3(s.gx, s.gy, s.gz);

    bool startCond = (a_xy_g >= ACC_START_XY_G) || (gyro_mag >= GYRO_START_RAD_S);
    bool restCond =
      (fabsf(a_mag_g - 1.0f) <= ACC_REST_EPS_G) &&
      (fabsf(s.gx) <= GYRO_REST_RAD_S) &&
      (fabsf(s.gy) <= GYRO_REST_RAD_S) &&
      (fabsf(s.gz) <= GYRO_REST_RAD_S);

    uint32_t nowUs = (uint32_t)micros();

    if (state == IDLE) {
      restStartTick = 0;
      if (startCond) {
        // Reset per-throw metadata
        gThrow.count = 0;
        gThrow.overflowed = false;
        gThrow.start_us = nowUs;
        gThrow.end_us = 0;

        ThresholdEvent ev{
          THROW_START, nowUs,
          s.ax_g, s.ay_g, s.az_g,
          s.gx, s.gy, s.gz,
          s.mx_uT, s.my_uT, s.mz_uT
        };
        xQueueSend(gEventQ, &ev, 0);

        gRing.reset();
        recording = true;
        state = ACTIVE;

        ImuSample frame{ nowUs, s.ax_g, s.ay_g, s.az_g, s.gx, s.gy, s.gz, s.mx_uT, s.my_uT, s.mz_uT };
        gRing.push(frame);
        if (gLoggerTaskHandle) xTaskNotifyGive(gLoggerTaskHandle);
      }
    } else { // ACTIVE
      if (recording) {
        ImuSample frame{ nowUs, s.ax_g, s.ay_g, s.az_g, s.gx, s.gy, s.gz, s.mx_uT, s.my_uT, s.mz_uT };
        gRing.push(frame);
        if (gLoggerTaskHandle) xTaskNotifyGive(gLoggerTaskHandle);
      }

      if (restCond) {
        if (restStartTick == 0) restStartTick = xTaskGetTickCount();
        if ((xTaskGetTickCount() - restStartTick) >= pdMS_TO_TICKS(REST_HOLD_MS)) {
          gThrow.end_us = nowUs;
          ThresholdEvent ev{
            THROW_END, nowUs,
            s.ax_g, s.ay_g, s.az_g,
            s.gx, s.gy, s.gz,
            s.mx_uT, s.my_uT, s.mz_uT
          };
          xQueueSend(gEventQ, &ev, 0);
          recording = false;
          state = IDLE;
          restStartTick = 0;
        }
      } else {
        restStartTick = 0;
      }
    }
  }
}
