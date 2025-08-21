#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "types.hpp"

// Polymorphic handles (exported)
extern class Adafruit_LSM6DS* gIMU;
extern TwoWire*               gIMUBus;
extern const char*            gIMUName;

extern class Adafruit_LIS3MDL* gMAG;
extern TwoWire*                gMAGBus;
extern const char*             gMAGName;

// One combined sample
struct Sample {
  float ax_g, ay_g, az_g;   // accel in g
  float gx, gy, gz;         // gyro in rad/s
  float mx_uT, my_uT, mz_uT;// mag in µT (0 if absent)
};

// Detection/config + read
bool detectIMU();
void configureIMU();
bool detectMAG();
void configureMAG();
Sample readSample();
