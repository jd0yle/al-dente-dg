#pragma once
#include <stddef.h>
#include <stdint.h>

// Initialize BLE (Nordic UART Service). Returns true if advertising started.
bool bleInit(const char* deviceName = "al-dente-dg");

// Connection state helpers
bool bleIsConnected();
bool bleTxReady();  // connected & TX characteristic has at least one subscriber

// Logging helpers (safe to call from telemetry thread)
void bleLog(const char* cstr);                    // send a C-string (newline OK)
void bleLogBuf(const uint8_t* data, size_t len);  // send raw bytes
void bleLogPrintf(const char* fmt, ...);          // printf-style convenience
