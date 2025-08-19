// src/Log.cpp
#include "Log.h"
#include <stdarg.h>

static log_sink_t g_sink = nullptr;

void log_attach(log_sink_t sink) { g_sink = sink; }

void LOGF(const char* fmt, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;

  // Always print to USB serial (use global ::Serial to avoid macro/replacement issues)
  ::Serial.printf("%s", buf);

  // Also mirror over BLE if a sink is attached (NEVER call LOGF/LOGLN here)
  if (g_sink) {
    size_t len = (size_t)((n > (int)sizeof(buf)) ? sizeof(buf) : n);
    g_sink(buf, len);
  }
}

void LOGLN(const char* s) {
  if (!s) s = "";
  ::Serial.println(s);
  if (g_sink) {
    g_sink(s, strlen(s));
    const char nl = '\n';
    g_sink(&nl, 1);
  }
}
