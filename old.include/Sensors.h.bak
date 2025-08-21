#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_LSM6DSOX.h>
#include <Adafruit_LIS3MDL.h>
#include <Adafruit_AHRS.h>
#include "Config.h"

class Sensors {
public:
  Sensors();
  bool begin();                 // init I²C, find sensors, configure ranges
  void getAGT(sensors_event_t& a, sensors_event_t& g, sensors_event_t& t);
  void getMag(sensors_event_t& m);

  // State/heuristics
  bool stationaryWindow();      // ~150 ms window test
  void calibrateGyroBias();
  bool throwStarted(const sensors_event_t& a, const sensors_event_t& g);
  bool throwEnded(float omg_rad_s, float acc_mps2); // debounced stillness
  void resetStillness();
  void resetStartDebounce() { startHold_ = 0; }

  // Bias helpers
  void getGyroBias(float out[3]) const;

#if FUSION_ENABLED
  void fusionUpdate(float grx, float gry, float grz,
                    float ax, float ay, float az,
                    bool haveMag, float mx_uT, float my_uT, float mz_uT);
#endif

  // Quick mag cal flags
  bool magQuickCalibrated() const; // true if offsets/scales differ from defaults

private:
  // I²C helper
  void beginAllI2C(uint32_t hz);
  void scanI2C();

  // devices
  Adafruit_LSM6DSOX imu6_;
  Adafruit_LIS3MDL  mag3_;
#if FUSION_ENABLED
  Adafruit_Madgwick  madgwick_;
#endif

  // buses
  struct I2CBus { TwoWire* wire; int sda, scl; const char* name; };
  I2CBus buses_[
#if defined(ARDUINO_ARCH_ESP32)
    2
#else
    1
#endif
  ];
  size_t numBuses_ = 0;

  // bias/cal
  float gyro_bias_[3] = {0,0,0};
  float mag_off_[3]   = {0,0,0}; // mG offset
  float mag_scale_[3] = {1,1,1}; // per-axis scale

  uint16_t stillSamples_ = 0;
  uint16_t startHold_    = 0;   // samples in-a-row exceeding start threshold
  bool imuOk_ = false, magOk_ = false;
};

