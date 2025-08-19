#pragma once
#include <Arduino.h>
#include <FS.h>
#include "Types.h"
#include "Storage.h"

class Recorder {
public:
  explicit Recorder(Storage& fs) : fs_(fs) {}

  void adoptLatestIfAny();
  bool start();                 // start new /throw_<ms>.bin
  bool append(const RawFrame& rf); // returns false on short-write failure
  void end(bool keepMetaUpdateOnly = false); // close; remove if 0 frames

  bool isRecording() const { return recording_; }
  const char* lastFileName() const { return lastFileName_; }
  void setLastFileName(const char* nm);
  size_t loggedBytes() const { return loggedBytes_; }
  uint32_t framesWritten() const { return framesWritten_; }

private:
  void resetCounters();

  Storage& fs_;
  File     logFile_;
  bool     logOpen_ = false;
  bool     recording_ = false;
  char     lastFileName_[40] = {0};
  uint32_t framesWritten_ = 0;
  size_t   loggedBytes_ = 0;
};

