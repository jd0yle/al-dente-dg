#include "Recorder.h"
#include "Config.h"
#include "Log.h"

void Recorder::resetCounters() { framesWritten_ = 0; loggedBytes_ = 0; }

void Recorder::adoptLatestIfAny() {
  // No-op here; main will set via setLastFileName(Storage.latestThrowName()) if desired.
}

void Recorder::setLastFileName(const char* nm) {
  if (!nm) { lastFileName_[0] = '\0'; return; }
  strncpy(lastFileName_, nm, sizeof(lastFileName_)-1); lastFileName_[sizeof(lastFileName_)-1] = '\0';
}

bool Recorder::start() {
  LOGLN("Checking storage space");
  // Try to meet the target by deleting old throws
  if (!fs_.ensureFreeSpace(MIN_FREE_TO_START)) {
    // If we couldn't free enough, but the FS can still create a file, try anyway.
    LOGF("Not enough free space (have=%u need=%u); attempting best-effort open…\n",
                  (unsigned)fs_.freeBytes(), (unsigned)MIN_FREE_TO_START);
    if (!fs_.probeCreatable()) {
      LOGLN("FS cannot create new files; delete or format needed.");
      return false;
    }
  }

  snprintf(lastFileName_, sizeof(lastFileName_), "/throw_%lu.bin", millis());

  LOGLN("Opening file for writing");

  logFile_ = fs_.openForWrite(lastFileName_);
  if (!logFile_) {
    LOGLN("Open failed at start");
    lastFileName_[0] = '\0';
    return false;
  }

  logOpen_ = true;
  recording_ = true;
  resetCounters();
  LOGLN("Recording started.");
  return true;
}


bool Recorder::append(const RawFrame& rf) {
  if (!recording_ || !logOpen_) return false;
  size_t wr = 0;
  for (int attempt = 0; attempt < 3 && wr != sizeof(RawFrame); attempt++) {
    wr = logFile_.write((const uint8_t*)&rf, sizeof(RawFrame));
    if (wr == sizeof(RawFrame)) break;
    LOGF("Short write attempt %d: %u/%u\n", attempt+1, (unsigned)wr, (unsigned)sizeof(RawFrame));
    yield(); delay(2);
  }
  if (wr != sizeof(RawFrame)) {
    LOGF("Write short (%u/%u); aborting recording.\n", (unsigned)wr, (unsigned)sizeof(RawFrame));
    if (logOpen_) { logFile_.close(); logOpen_ = false; }
    if (lastFileName_[0]) { fs_.removePath(lastFileName_); lastFileName_[0] = '\0'; }
    resetCounters(); recording_ = false; return false;
  }
  loggedBytes_ += wr; framesWritten_++;
  if ((framesWritten_ & 0xFF) == 0) logFile_.flush(); // periodic flush
  return true;
}

void Recorder::end(bool /*keepMetaUpdateOnly*/) {
  if (!recording_) return;
  if (logOpen_) {
    if (framesWritten_ < MIN_THROW_FRAMES) {
      logFile_.close(); logOpen_ = false; fs_.removePath(lastFileName_); lastFileName_[0] = '\0';
      LOGF("Ended short (%u frames < %u); removed file.\n",
      +                    (unsigned)framesWritten_, (unsigned)MIN_THROW_FRAMES);
    } else {
      logFile_.close(); logOpen_ = false;
      LOGF("Recording ended. %u bytes, %u frames.\n", (unsigned)loggedBytes_, (unsigned)framesWritten_);
    }
  } else {
    if (framesWritten_ < MIN_THROW_FRAMES && lastFileName_[0]) {
      fs_.removePath(lastFileName_); lastFileName_[0] = '\0';
      LOGLN("No log opened; nothing to close.");
    }
  }
  recording_ = false; resetCounters();
}

