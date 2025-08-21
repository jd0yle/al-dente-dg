#pragma once
#include <stdint.h>

// Simple status LED API
void ledInit();
void ledSetRGB(uint8_t r, uint8_t g, uint8_t b);

inline void ledBoot()        { ledSetRGB(255, 255,   0); }   // yellow
inline void ledReady()       { ledSetRGB(255,   0, 128); }   // fuchsia
inline void ledThrowStart()  { ledSetRGB(  0, 255, 255); }   // cyan
inline void ledThrowEnd()    { ledReady(); }                 // back to fuchsia

// flash green/cyan/green/cyan (non-blocking-ish, short delays)
void ledFlashFileWritten();
void ledFlashFileNotWritten();
