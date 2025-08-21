#include "Sensors.h"
#include "Config.h"
#include "Log.h"

Sensors::Sensors() {
#if defined(ARDUINO_ARCH_ESP32)
  buses_[0] = { &Wire1, SDA_STEMMA, SCL_STEMMA, "Wire1(STEMMA)" };
  buses_[1] = { &Wire,  SDA_MAIN,   SCL_MAIN,   "Wire(pads)" };
  numBuses_ = 2;
#else
  buses_[0] = { &Wire,  SDA_MAIN,   SCL_MAIN,   "Wire(pads)" };
  numBuses_ = 1;
#endif
}

void Sensors::beginAllI2C(uint32_t hz) {
  for (size_t i = 0; i < numBuses_; i++) {
    buses_[i].wire->begin(buses_[i].sda, buses_[i].scl);
    buses_[i].wire->setClock(hz);
  }
}

void Sensors::scanI2C() {
  for (size_t bi = 0; bi < numBuses_; bi++) {
    auto& b = buses_[bi];
    LOGF("I2C scan on %s (SDA=%d, SCL=%d):\n", b.name, b.sda, b.scl);
    uint8_t found = 0;
    for (uint8_t addr = 1; addr < 127; addr++) {
      b.wire->beginTransmission(addr);
      if (b.wire->endTransmission() == 0) {
        LOGF("  - 0x%02X\n", addr);
        found++;
      }
    }
    if (!found) LOGLN("  (no devices found)");
  }
}

bool Sensors::begin() {
  beginAllI2C(400000);
  scanI2C();

  const uint8_t LSM_ADDRS[] = { 0x6A, 0x6B };
  const uint8_t LIS_ADDRS[] = { 0x1C, 0x1E };

  imuOk_ = false; magOk_ = false;
  for (size_t bi = 0; bi < numBuses_ && !imuOk_; bi++) {
    auto& b = buses_[bi];
    for (uint8_t a : LSM_ADDRS) {
      if (imu6_.begin_I2C(a, b.wire)) { LOGF("LSM6DSOX @ 0x%02X on %s\n", a, b.name); imuOk_ = true; break; }
    }
  }
  for (size_t bi = 0; bi < numBuses_ && !magOk_; bi++) {
    auto& b = buses_[bi];
    for (uint8_t a : LIS_ADDRS) {
      if (mag3_.begin_I2C(a, b.wire)) { LOGF("LIS3MDL  @ 0x%02X on %s\n", a, b.name); magOk_ = true; break; }
    }
  }

  if (!imuOk_ || !magOk_) return false;

  // Configure sensors
  imu6_.setAccelRange(LSM6DS_ACCEL_RANGE_16_G);
  imu6_.setGyroRange(LSM6DS_GYRO_RANGE_2000_DPS);
  imu6_.setAccelDataRate(LSM6DS_RATE_1_66K_HZ);
  imu6_.setGyroDataRate(LSM6DS_RATE_1_66K_HZ);

  mag3_.setPerformanceMode(LIS3MDL_ULTRAHIGHMODE);
  mag3_.setOperationMode(LIS3MDL_CONTINUOUSMODE);
  mag3_.setDataRate(LIS3MDL_DATARATE_155_HZ);
  mag3_.setRange(LIS3MDL_RANGE_4_GAUSS);

#if FUSION_ENABLED
  madgwick_.begin(FS_HZ);
#endif
  return true;
}

void Sensors::getAGT(sensors_event_t& a, sensors_event_t& g, sensors_event_t& t) {
  imu6_.getEvent(&a,&g,&t);
}

void Sensors::getMag(sensors_event_t& m) {
  mag3_.getEvent(&m);
}

bool Sensors::stationaryWindow() {
  sensors_event_t a, g, t;
  const int N = 150;
  float sumOmg = 0.0f;
  float sumDeltaG = 0.0f;
  for (int i = 0; i < N; i++) {
    imu6_.getEvent(&a, &g, &t);
    const float omg = sqrtf(g.gyro.x*g.gyro.x + g.gyro.y*g.gyro.y + g.gyro.z*g.gyro.z);
    const float acc = sqrtf(a.acceleration.x*a.acceleration.x + a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z);
    sumOmg    += omg;
    sumDeltaG += fabsf(acc - G0);
    //LOGF("Sensors::stationaryWindow delay for %d us\n", DT_US);
    delayMicroseconds(DT_US);
  }
  const float avgOmg    = sumOmg / N;
  const float avgDeltaG = sumDeltaG / N;
  return (avgOmg < 0.15f) && (avgDeltaG < 0.40f);
}

void Sensors::calibrateGyroBias() {
  const int N=1000; float sx=0,sy=0,sz=0; sensors_event_t a,g,t;
  for (int i=0;i<N;i++){ imu6_.getEvent(&a,&g,&t); sx+=g.gyro.x; sy+=g.gyro.y; sz+=g.gyro.z; delayMicroseconds(DT_US); }
  gyro_bias_[0]=sx/N; gyro_bias_[1]=sy/N; gyro_bias_[2]=sz/N;
}

// ---------- UPDATED START/END LOGIC BELOW ----------

bool Sensors::throwStarted(const sensors_event_t& a, const sensors_event_t& g) {
  // Angular speed (rad/s) and |accel - 1g| (m/s^2)
  const float omg = sqrtf(g.gyro.x*g.gyro.x + g.gyro.y*g.gyro.y + g.gyro.z*g.gyro.z);
  const float acc = sqrtf(a.acceleration.x*a.acceleration.x +
                          a.acceleration.y*a.acceleration.y +
                          a.acceleration.z*a.acceleration.z);
  const float dAcc = fabsf(acc - G0);

  // Use existing config names: need BOTH conditions for a brief window
  const bool over = (omg > START_MIN_OMG_RAD_S) && (dAcc > START_MIN_DELTA_G_MPS2);
  if (over) {
    if (startHold_ < 0xFFFF) startHold_++;
  } else {
    startHold_ = 0;
  }
  return (startHold_ >= START_DEBOUNCE_SAMPLES);
}

bool Sensors::throwEnded(float omg_rad_s, float acc_mps2) {
  // Hysteretic stillness window (use END_* from Config.h)
  const bool stillNow = (omg_rad_s < END_OMG_RAD_S) &&
                        (fabsf(acc_mps2 - G0) < END_ACC_DEV_MPS2);
  if (stillNow) {
    if (stillSamples_ < 0xFFFF) stillSamples_++;
  } else {
    stillSamples_ = 0;
  }
  return (stillSamples_ >= END_STILL_SAMPLES);
}

void Sensors::resetStillness() { stillSamples_ = 0; startHold_ = 0; }

void Sensors::getGyroBias(float out[3]) const { out[0]=gyro_bias_[0]; out[1]=gyro_bias_[1]; out[2]=gyro_bias_[2]; }

#if FUSION_ENABLED
void Sensors::fusionUpdate(float grx, float gry, float grz,
                           float ax, float ay, float az,
                           bool haveMag, float mx_uT, float my_uT, float mz_uT) {
  if (haveMag) madgwick_.update(grx, gry, grz, ax, ay, az, mx_uT, my_uT, mz_uT);
  else         madgwick_.updateIMU(grx, gry, grz, ax, ay, az);
}
#endif

bool Sensors::magQuickCalibrated() const {
  return (mag_scale_[0]!=1 || mag_scale_[1]!=1 || mag_scale_[2]!=1 ||
          mag_off_[0]!=0  || mag_off_[1]!=0  || mag_off_[2]!=0);
}
