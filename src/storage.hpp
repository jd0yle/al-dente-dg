#pragma once
#include <Arduino.h>
#include "types.hpp"

// Global throw buffer
extern ThrowBuffer gThrow;

// Allocation
size_t chooseCapacitySamples();
bool   allocThrowBuffer(size_t capSamples);
void   freeThrowBuffer();

// SPIFFS helpers
bool   ensureSpiffsMounted();
void   printSpiffsStats(const char* tag);

// Duration helpers
inline float     throwDurationSeconds() {
  uint32_t delta_us = gThrow.end_us - gThrow.start_us; // handles wrap
  return (float)delta_us / 1e6f;
}
inline uint32_t  throwDurationMillis() {
  return (gThrow.end_us - gThrow.start_us) / 1000u;
}

// Write buffer to SPIFFS (applies minimum-duration filter)
bool   flushThrowToSPIFFS();
