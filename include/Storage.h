#pragma once
#include <Arduino.h>
#include <FS.h>
#include <SPIFFS.h>

class Storage {
public:
  bool   begin();
  size_t freeBytes() const;

  // Space management
  bool   ensureFreeSpace(size_t minFree);
  bool   deleteOldestThrow();
  bool   eraseAllThrows();      // only /throw_*.bin

  // File ops
  String latestThrowName();
  bool   exists(const char* path) const;
  size_t fileSize(const char* path) const;
  File   openForWrite(const char* path);
  File   openForRead(const char* path);
  bool   removePath(const char* path);

  // ---- Admin/diagnostics helpers ----
  void   printStats(const char* tag = nullptr) const;
  void   listRoot() const;
  bool   eraseAllFiles();       // delete EVERY file in /
  bool   formatFS();            // SPIFFS.format()
  bool   probeCreatable();      // try create+write+delete /.probe.tmp
  size_t countThrows() const;   // number of /throw_*.bin
};
