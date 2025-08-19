#include "Led.h"
#include <Adafruit_NeoPixel.h>
#include "Config.h"

static Adafruit_NeoPixel s_neop(1, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

void Led::begin(uint8_t brightness) {
  s_neop.begin();
  s_neop.setBrightness(brightness);
  s_neop.show();
}

void Led::set(uint8_t r, uint8_t g, uint8_t b) {
  s_neop.setPixelColor(0, s_neop.Color(r, g, b));
  s_neop.show();
}

