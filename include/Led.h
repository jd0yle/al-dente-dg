#pragma once
#include <Arduino.h>

namespace Led {
  void begin(uint8_t brightness = 40);
  void set(uint8_t r, uint8_t g, uint8_t b);
  inline void pink()   { set(255,   0, 128); }
  inline void blue()   { set(  0,   0, 255); }
  inline void green()  { set(  0, 255,   0); }
  inline void yellow() { set(  0, 255, 255); }
}

