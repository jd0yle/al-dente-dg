#pragma once
#include <Arduino.h>
#include "Config.h"

#pragma pack(push,1)
struct RawFrame {
  int16_t ax, ay, az;    // (m/s^2)*1000
  int16_t gx, gy, gz;    // dps * 16
  int16_t mx, my, mz;    // mG
  uint16_t dt_us_div32;  // loop dt / 32
};
#pragma pack(pop)

