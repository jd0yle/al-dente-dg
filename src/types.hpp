#pragma once
#include <Arduino.h>
#include <math.h>  // if not already present

// ===================== Config toggles/options =====================
#define ENABLE_SPIFFS_FLUSH  1                 // set 0 to disable writing a file on END
#define ENABLE_SERIAL        true              // runtime prints on/off
static constexpr const char* FILE_PREFIX = "/throw_";

// Start thresholds
static constexpr float ACC_START_XY_G   = 2.0f;                       // accel XY magnitude (g)
static constexpr float GYRO_START_RAD_S = 200.0f * (float)M_PI / 180.0f; // ~200 °/s

// End ("rest") thresholds
static constexpr float ACC_REST_EPS_G   = 0.05f;                      // | |a|_g - 1.0 | <= 0.05g
static constexpr float GYRO_REST_RAD_S  = 5.0f * (float)M_PI / 180.0f; // each axis <= ~5 °/s
static constexpr uint32_t REST_HOLD_MS  = 250;                        // sustain rest

// Only save throws longer than this:
static constexpr uint32_t MINIMUM_THROW_DURATION_MS = 2000;          // 2 seconds

// Buses / timing
static constexpr uint32_t I2C_CLOCK_HZ  = 400000;  // 400 kHz
static constexpr uint32_t IMU_PERIOD_MS = 5;       // ~200 Hz

// Conversions
static constexpr float TO_G    = 1.0f / 9.80665f;
static constexpr float RAD2DEG = 57.29577951308232f;

// ... BLE
#define ENABLE_BLE             true
#define ENABLE_BLE_LOG_SAMPLES false   // set true if you want per-sample lines over BLE
#define BLE_DEVICE_NAME        "al-dente-dg"
// ...

// ===================== Shared types =====================
enum EventType : uint8_t { THROW_START = 1, THROW_END = 2 };

struct ThresholdEvent {
  EventType type;
  uint32_t  t_us;
  float     ax_g, ay_g, az_g;           // accel (g)
  float     gx_rads, gy_rads, gz_rads;  // gyro (rad/s)
  float     mx_uT,  my_uT,  mz_uT;      // mag (µT)
};

struct ImuSample {
  uint32_t t_us;
  float    ax_g, ay_g, az_g;
  float    gx_rads, gy_rads, gz_rads;
  float    mx_uT,  my_uT,  mz_uT;
};

struct ThrowBuffer {
  ImuSample* data = nullptr;   // preallocated buffer
  size_t     cap   = 0;        // capacity (samples)
  size_t     count = 0;        // used (samples)
  bool       overflowed = false;
  uint32_t   start_us = 0;
  uint32_t   end_us   = 0;
};
