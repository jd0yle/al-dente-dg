#pragma once
#include <Arduino.h>

typedef void (*log_sink_t)(const char*, size_t);

// Attach/detach a sink that will receive log text (optional)
void log_attach(log_sink_t sink);

// Use these instead of LOGF / Serial.println for mirrored logs
void LOGF(const char* fmt, ...);
void LOGLN(const char* s);
