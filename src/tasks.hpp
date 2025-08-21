#pragma once
#include <Arduino.h>
#include <math.h>
#include "types.hpp"
#include "spsc_ring.hpp"

// Shared RTOS objects (defined once in telemetry_thread.cpp)
extern QueueHandle_t gEventQ;
extern TaskHandle_t  gLoggerTaskHandle;

// Inter-core ring buffer (IMU -> Telemetry)
constexpr size_t RING_CAP = 1024;
extern SpscRing<ImuSample, RING_CAP> gRing;

// Task entry points
void imuMonitorThread(void* pv);   // Core 1: IMU sampling, event detection
void telemetryThread(void* pv);    // Core 0: logging, storage, (future) BLE
