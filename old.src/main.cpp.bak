#include <Arduino.h>
#include "Config.h"
#include "Types.h"
#include "Led.h"
#include "Sensors.h"
#include "Storage.h"
#include "Recorder.h"
#include "BleFileService.h"
#include "Log.h"

// Globals (singletons for simplicity)
static Sensors        sensors;
static Storage        storage;
static Recorder       recorder(storage);
static BleFileService ble(storage, recorder, sensors);

// Simple re-arm sequence
static void rearmAfterPause(const char* why) {
  LOGF("Re-arming... (%s)\n", why ? why : "reason");
  storage.printStats(" rearm");
  uint32_t t0 = millis();
  while (!sensors.stationaryWindow() && (millis() - t0) < 5000) delay(100);
  sensors.calibrateGyroBias();
  sensors.resetStillness();
  Led::pink();
  ble.updateMeta();
}

void setup() {
  Serial.begin(115200); delay(200);
  Led::begin();
  Led::yellow(); delay(80); Led::green(); delay(80); Led::blue(); delay(80); Led::pink(); delay(80); Led::yellow();

  storage.begin();
  // Danger: wipes SPIFFS (all files).
  // storage.formatFS();  // uncomment, upload once, then comment it back out

  storage.printStats(" boot");
  String latest = storage.latestThrowName(); if (latest.length()) recorder.setLastFileName(latest.c_str());

  if (!sensors.begin()) {
    LOGLN("IMU init failed — check I2C wiring/addresses/bus.");
    while (1) { Led::yellow(); delay(150); Led::set(0,0,0); delay(150); }
  }

  // Initial arm (best-effort stillness)
  LOGLN("Waiting for stillness...");
  uint32_t waitStart = millis();
  while (!sensors.stationaryWindow()) {
    if (millis() - waitStart > 3000) { LOGLN("Continuing without perfect stillness (best-effort bias)."); break; }
    delay(50);
  }
  sensors.calibrateGyroBias();

  ble.begin();
  ble.updateMeta();
  LOGLN("Armed. Ready to record.");
  Led::pink();
}

void loop() {
  static uint32_t lastFusionUs = micros();
  static uint32_t magDecim = 0;

  sensors_event_t a,g,t; sensors.getAGT(a,g,t);

  // Start condition
  if (!recorder.isRecording() && sensors.throwStarted(a,g)) {
    if (!recorder.start()) { rearmAfterPause("low space / open failed"); return; }
    Led::blue();
  } else if (!recorder.isRecording()) {
    delayMicroseconds(DT_US);
    ble.tick();
    return;
  }

  // ----- Recording path -----
  // Decimated mag
  sensors_event_t m; bool haveMag = false; float mx_mG=0, my_mG=0, mz_mG=0;
  if (magDecim++ >= MAG_RATE_DIV-1) {
    magDecim = 0; sensors.getMag(m); haveMag = true;
    // uT -> mG (1 uT = 10 mG); no quick cal values applied here — hooks ready in Sensors if needed later
    mx_mG = (m.magnetic.x*10.0f);
    my_mG = (m.magnetic.y*10.0f);
    mz_mG = (m.magnetic.z*10.0f);
  }

  // Build raw frame
  RawFrame rf;
  rf.ax = (int16_t)(a.acceleration.x * ACC_LSB_PER_G);
  rf.ay = (int16_t)(a.acceleration.y * ACC_LSB_PER_G);
  rf.az = (int16_t)(a.acceleration.z * ACC_LSB_PER_G);

  float gb[3]; sensors.getGyroBias(gb);
  float gx = g.gyro.x - gb[0];
  float gy = g.gyro.y - gb[1];
  float gz = g.gyro.z - gb[2];

  const float gx_dps = gx * (180.0f / PI);
  const float gy_dps = gy * (180.0f / PI);
  const float gz_dps = gz * (180.0f / PI);
  rf.gx = (int16_t)(gx_dps * GYRO_LSB_PER_DPS);
  rf.gy = (int16_t)(gy_dps * GYRO_LSB_PER_DPS);
  rf.gz = (int16_t)(gz_dps * GYRO_LSB_PER_DPS);

  if (haveMag) { rf.mx = (int16_t)mx_mG; rf.my = (int16_t)my_mG; rf.mz = (int16_t)mz_mG; }
  else         { rf.mx = rf.my = rf.mz = 0; }
  rf.dt_us_div32 = DT_US_DIV32;

  if (!recorder.append(rf)) { // short-write
    ble.updateMeta(); storage.ensureFreeSpace(MIN_FREE_AFTER_SHORT_WRITE); rearmAfterPause("short write"); return;
  }


  #if FUSION_ENABLED
        {
          const float ax = rf.ax / ACC_LSB_PER_G; // m/s^2
          const float ay = rf.ay / ACC_LSB_PER_G;
          const float az = rf.az / ACC_LSB_PER_G;
          const float grx = (rf.gx / GYRO_LSB_PER_DPS) * (PI/180.0f);
          const float gry = (rf.gy / GYRO_LSB_PER_DPS) * (PI/180.0f);
          const float grz = (rf.gz / GYRO_LSB_PER_DPS) * (PI/180.0f);
          const float mx_uT = mx_mG / 10.0f; const float my_uT = my_mG / 10.0f; const float mz_uT = mz_mG / 10.0f;
          sensors.fusionUpdate(grx, gry, grz, ax, ay, az, haveMag, mx_uT, my_uT, mz_uT);
        }
  #endif

  // End detection
  const float omg_rad_s = sqrtf(gx*gx + gy*gy + gz*gz);
  const float acc_mps2  = sqrtf(a.acceleration.x*a.acceleration.x + a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z);
  if (sensors.throwEnded(omg_rad_s, acc_mps2)) {
    recorder.end();
    ble.updateMeta();
    Led::pink();
    rearmAfterPause("throw ended");
  }

  // Cadence keep
  uint32_t now = micros(); int32_t wait = (int32_t)DT_US - (int32_t)(now - lastFusionUs); if (wait > 0) delayMicroseconds(wait); lastFusionUs = micros();
}

