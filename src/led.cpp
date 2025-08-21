#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "led.hpp"

// This board exposes the built-in LED as PIN_NEOPIXEL,
// and its power enable as NEOPIXEL_POWER (pulled HIGH by default). :contentReference[oaicite:0]{index=0}

#ifndef PIN_NEOPIXEL
# error "This board must define PIN_NEOPIXEL"
#endif

static Adafruit_NeoPixel strip(1, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);

void ledInit() {
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, HIGH);  // ensure LED is powered (usually already high). :contentReference[oaicite:1]{index=1}
#endif
  strip.begin();
  strip.show(); // off
}

void ledSetRGB(uint8_t r, uint8_t g, uint8_t b) {
  strip.setPixelColor(0, strip.Color(r, g, b));
  strip.show();
}

void ledFlashFileWritten() {
  // quick: green -> cyan -> green -> cyan
  const TickType_t d = pdMS_TO_TICKS(120);
  ledSetRGB(  0,255,  0); vTaskDelay(d);
  ledSetRGB(  0,255,255); vTaskDelay(d);
  ledSetRGB(  0,255,  0); vTaskDelay(d);
  ledSetRGB(  0,255,255); vTaskDelay(d);
  // return to "ready"
  ledReady();
}

void ledFlashFileNotWritten() {
  const TickType_t d = pdMS_TO_TICKS(120);
  ledSetRGB(  255, 0,  0); vTaskDelay(d);
  ledSetRGB(  0,255,255); vTaskDelay(d);
  ledSetRGB(  255, 0,  0); vTaskDelay(d);
  ledSetRGB(  0,255,255); vTaskDelay(d);
  // return to "ready"
  ledReady();
}
