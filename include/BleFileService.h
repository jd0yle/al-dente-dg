#pragma once
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <ArduinoJson.h>
#include "Config.h"
#include "Storage.h"
#include "Recorder.h"
#include "Sensors.h"
#include "Led.h"
#include "Log.h"   // ⬅ add at top with the other includes


class BleFileService {
public:
  BleFileService(Storage& fs, Recorder& rec, Sensors& sens)
    : fs_(fs), rec_(rec), sens_(sens) {}

  void begin();
  void tick();                  // handle pending transfer
  void updateMeta();

private:
  void buildMetaJson(char* out, size_t outlen);
  void streamLatestFile();

  Storage&  fs_;
  Recorder& rec_;
  Sensors&  sens_;

  NimBLEServer*         server_  = nullptr;
  NimBLEService*        svc_     = nullptr;
  NimBLECharacteristic* meta_    = nullptr; // READ
  NimBLECharacteristic* data_    = nullptr; // NOTIFY
  NimBLECharacteristic* ctrl_    = nullptr; // WRITE
  NimBLECharacteristic* log_  = nullptr;   // LOG


  volatile bool xferRequested_ = false;

  friend struct _CtrlCallbacks; // to set xferRequested_

  static BleFileService* self_;            // singleton for sink
  static void bleLogSink_(const char* s, size_t len);
  void notifyLog_(const char* s, size_t len);
};

