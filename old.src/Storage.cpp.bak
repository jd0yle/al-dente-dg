#include "Storage.h"
#include "Log.h"

// -----------------------------------------------------------------------------
// Helpers: normalize file paths so SPIFFS ops always see "/name..." (no mount)
// -----------------------------------------------------------------------------
static String stripMountPrefix(const String& p) {
  // ESP32 SPIFFS often reports "/spiffs/..." in debug and openNextFile().name()
  const String pref = "/spiffs";
  if (p.startsWith(pref)) return p.substring(pref.length());
  return p;
}

static String ensureLeadingSlash(String s) {
  if (!s.startsWith("/")) s = "/" + s;
  return s;
}

static String canonicalPath(const String& raw) {
  return ensureLeadingSlash(stripMountPrefix(raw));
}

static String baseName(const String& p) {
  int i = p.lastIndexOf('/');
  return (i >= 0) ? p.substring(i + 1) : p;
}

// -----------------------------------------------------------------------------
// Basic FS
// -----------------------------------------------------------------------------
bool Storage::begin() {
  if (!SPIFFS.begin(true)) { LOGLN("SPIFFS mount failed"); return false; }
  return true;
}

size_t Storage::freeBytes() const {
  return SPIFFS.totalBytes() > SPIFFS.usedBytes()
           ? (size_t)(SPIFFS.totalBytes() - SPIFFS.usedBytes())
           : 0;
}

// -----------------------------------------------------------------------------
// Space management
// -----------------------------------------------------------------------------
bool Storage::deleteOldestThrow() {
  File root = SPIFFS.open("/");
  String oldestPath;        // canonical: starts with "/"
  uint32_t oldestTs = UINT32_MAX;

  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name(); f.close();
    String canon  = canonicalPath(nmFull); // "/throw_123.bin" or "/whatever"
    String base   = baseName(canon);       // "throw_123.bin"

    if (!base.startsWith("throw_") || !base.endsWith(".bin")) continue;

    const char* p = base.c_str() + 6; // after "throw_"
    uint32_t ts = 0;
    while (*p && isdigit((unsigned char)*p)) { ts = ts*10 + (*p - '0'); p++; }
    if (ts < oldestTs) { oldestTs = ts; oldestPath = canon; }
  }

  if (oldestPath.length()) {
    LOGF("Deleting oldest: %s\n", oldestPath.c_str());
    bool ok = SPIFFS.remove(oldestPath.c_str());
    if (!ok) LOGF("[SPIFFS] remove failed for %s\n", oldestPath.c_str());
    return ok;
  }
  return false;
}

bool Storage::ensureFreeSpace(size_t minFree) {
  size_t deletions = 0;
  size_t freeNow   = freeBytes();

  // 1) If below threshold, delete oldest until we have enough raw bytes (or nothing left).
  for (int i = 0; i < 16 && freeNow < minFree; ++i) {
    if (!deleteOldestThrow()) break;
    ++deletions;
    freeNow = freeBytes();
  }

  // 2) Even if bytes look OK, verify we can create a new object.
  //    If probe fails, delete oldest and retry (handles index/GC pressure).
  bool probeOK = probeCreatable();
  for (int i = 0; i < 32 && !probeOK; ++i) {
    if (!deleteOldestThrow()) break;   // nothing left to delete
    ++deletions;
    probeOK = probeCreatable();
  }

  freeNow = freeBytes();
  LOGF("ensureFreeSpace: free=%u (need %u), deletions=%u, probe=%s\n",
       (unsigned)freeNow, (unsigned)minFree, (unsigned)deletions, probeOK ? "OK" : "FAIL");

  return (freeNow >= minFree) && probeOK;
}

bool Storage::eraseAllThrows() {
  bool any=false; File root = SPIFFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name(); f.close();
    String canon  = canonicalPath(nmFull);
    String base   = baseName(canon);
    if (base.startsWith("throw_") && base.endsWith(".bin")) {
      if (SPIFFS.remove(canon.c_str())) { any=true; LOGF("Deleted %s\n", canon.c_str()); }
    }
  }
  return any;
}

// -----------------------------------------------------------------------------
// File ops
// -----------------------------------------------------------------------------
String Storage::latestThrowName() {
  File root = SPIFFS.open("/");
  uint32_t bestTs = 0; String best; // canonical path returned (starts with "/")

  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name(); f.close();
    String canon  = canonicalPath(nmFull);
    String base   = baseName(canon);
    if (!base.startsWith("throw_") || !base.endsWith(".bin")) continue;

    const char* p = base.c_str() + 6;
    uint32_t ts = 0;
    while (*p && isdigit((unsigned char)*p)) { ts = ts*10 + (*p - '0'); p++; }
    if (ts > bestTs) { bestTs = ts; best = canon; }
  }
  if (best.length()) LOGF("Latest throw file: %s\n", best.c_str());
  return best;
}

bool   Storage::exists(const char* path) const { return SPIFFS.exists(canonicalPath(path).c_str()); }
size_t Storage::fileSize(const char* path) const {
  File f = SPIFFS.open(canonicalPath(path).c_str(), "r");
  size_t s = f ? (size_t)f.size() : 0; if (f) f.close(); return s;
}
File   Storage::openForWrite(const char* path) { return SPIFFS.open(canonicalPath(path).c_str(), FILE_WRITE); }
File   Storage::openForRead (const char* path) { return SPIFFS.open(canonicalPath(path).c_str(), "r"); }
bool   Storage::removePath  (const char* path) { return SPIFFS.remove(canonicalPath(path).c_str()); }

// -----------------------------------------------------------------------------
// Diagnostics/admin
// -----------------------------------------------------------------------------
void Storage::printStats(const char* tag) const {
  LOGF("[SPIFFS%s] total=%u used=%u free=%u\n",
                tag ? tag : "",
                (unsigned)SPIFFS.totalBytes(),
                (unsigned)SPIFFS.usedBytes(),
                (unsigned)freeBytes());
}

void Storage::listRoot() const {
  File root = SPIFFS.open("/");
  LOGLN("== SPIFFS / listing ==");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name();
    size_t sz = f.size();
    f.close();
    String canon = canonicalPath(nmFull);
    LOGF("  %s  (%u bytes)\n", canon.c_str(), (unsigned)sz);
  }
  LOGLN("========================");
}

bool Storage::eraseAllFiles() {
  bool any=false; File root = SPIFFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name(); f.close();
    String canon  = canonicalPath(nmFull);
    if (canon.length() > 1 && canon[0] == '/') { // skip root
      if (SPIFFS.remove(canon.c_str())) { any=true; LOGF("Deleted %s\n", canon.c_str()); }
    }
  }
  return any;
}

bool Storage::formatFS() {
  LOGLN("Formatting SPIFFS…");
  bool ok = SPIFFS.format();
  LOGF("Format %s\n", ok ? "OK" : "FAILED");
  return ok;
}

bool Storage::probeCreatable() {
  File f = SPIFFS.open("/.probe.tmp", FILE_WRITE);
  if (!f) return false;
  uint8_t b = 0;
  bool ok = f.write(&b, 1) == 1;
  f.close();
  SPIFFS.remove("/.probe.tmp");
  return ok;
}

size_t Storage::countThrows() const {
  size_t n = 0; File root = SPIFFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String nmFull = f.name(); f.close();
    String canon  = canonicalPath(nmFull);
    String base   = baseName(canon);
    if (base.startsWith("throw_") && base.endsWith(".bin")) n++;
  }
  return n;
}
