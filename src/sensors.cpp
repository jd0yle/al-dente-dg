#include "sensors.hpp"
#include <Adafruit_Sensor.h>
#include <Adafruit_LSM6DS.h>
#include <Adafruit_LSM6DSOX.h>
#include <Adafruit_LSM6DS33.h>
#include <Adafruit_ISM330DHCX.h>
#include <Adafruit_LIS3MDL.h>
#include "types.hpp"

// Globals
Adafruit_LSM6DS*  gIMU     = nullptr;
TwoWire*          gIMUBus  = nullptr;
const char*       gIMUName = "unknown";

Adafruit_LIS3MDL* gMAG     = nullptr;
TwoWire*          gMAGBus  = nullptr;
const char*       gMAGName = "LIS3MDL";

// ---------- IMU detection ----------
static bool tryBeginIMUOn(TwoWire* bus, uint8_t addr, const char*& outName) {
  { auto* p = new Adafruit_LSM6DSOX();   if (p->begin_I2C(addr, bus)) { gIMU=p; gIMUBus=bus; outName="LSM6DSOX";   return true; } delete p; }
  { auto* p = new Adafruit_LSM6DS33();   if (p->begin_I2C(addr, bus)) { gIMU=p; gIMUBus=bus; outName="LSM6DS33";   return true; } delete p; }
  { auto* p = new Adafruit_ISM330DHCX(); if (p->begin_I2C(addr, bus)) { gIMU=p; gIMUBus=bus; outName="ISM330DHCX"; return true; } delete p; }
  return false;
}

bool detectIMU() {
  Wire.begin();  Wire.setClock(I2C_CLOCK_HZ);
  Wire1.begin(); Wire1.setClock(I2C_CLOCK_HZ);
  const uint8_t addrs[] = { 0x6A, 0x6B };
  TwoWire* buses[] = { &Wire1, &Wire }; // prefer Wire1 first
  for (TwoWire* bus : buses) {
    for (uint8_t a : addrs) {
      const char* name = nullptr;
      if (tryBeginIMUOn(bus, a, name)) { gIMUName = name; return true; }
    }
  }
  return false;
}

void configureIMU() {
  gIMU->setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
  gIMU->setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  gIMU->setAccelDataRate(LSM6DS_RATE_208_HZ);
  gIMU->setGyroDataRate(LSM6DS_RATE_208_HZ);
}

// ---------- Magnetometer ----------
bool detectMAG() {
  const uint8_t addrs[] = { 0x1C, 0x1E };
  TwoWire* buses[] = { &Wire1, &Wire };
  for (TwoWire* bus : buses) {
    for (uint8_t a : addrs) {
      auto* m = new Adafruit_LIS3MDL();
      if (m->begin_I2C(a, bus)) { gMAG = m; gMAGBus = bus; return true; }
      delete m;
    }
  }
  return false;
}
void configureMAG() {
  if (!gMAG) return;
  // defaults are fine; uncomment to tune:
  // gMAG->setDataRate(LIS3MDL_DATARATE_155_HZ);
  // gMAG->setRange(LIS3MDL_RANGE_4_GAUSS);
  // gMAG->setPerformanceMode(LIS3MDL_UHIGHMODE);
  // gMAG->setOperationMode(LIS3MDL_CONTINUOUSMODE);
}

// ---------- Read combined sample ----------
Sample readSample() {
  sensors_event_t a, g, t;
  gIMU->getEvent(&a, &g, &t);
  Sample s;
  s.ax_g = a.acceleration.x * TO_G;
  s.ay_g = a.acceleration.y * TO_G;
  s.az_g = a.acceleration.z * TO_G;
  s.gx   = g.gyro.x;  s.gy = g.gyro.y;  s.gz = g.gyro.z; // rad/s
  if (gMAG) {
    sensors_event_t m;
    gMAG->getEvent(&m);
    s.mx_uT = m.magnetic.x; s.my_uT = m.magnetic.y; s.mz_uT = m.magnetic.z;
  } else {
    s.mx_uT = s.my_uT = s.mz_uT = 0.0f;
  }
  return s;
}
