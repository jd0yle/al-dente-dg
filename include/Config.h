#pragma once
#include <Arduino.h>

// ==== Feature flags ====
#ifndef FUSION_ENABLED
#define FUSION_ENABLED 1
#endif

// ==== Pins ====
#ifndef PIN_NEOPIXEL
#define PIN_NEOPIXEL 8
#endif

// I²C: main pads
#ifndef SDA_MAIN
#define SDA_MAIN 21
#endif
#ifndef SCL_MAIN
#define SCL_MAIN 22
#endif

// I²C: STEMMA (Wire1 on ESP32 QT Py Pico)
#ifndef SDA_STEMMA
#define SDA_STEMMA 22
#endif
#ifndef SCL_STEMMA
#define SCL_STEMMA 19
#endif

// ==== Firmware IDs ====
static constexpr const char* FW_NAME = "disc-imu";
static constexpr const char* FW_VER  = "1.0.1";

// ==== Sampling and formatting ====
static constexpr float    FS_HZ        = 1000.0f; // IMU loop rate
static constexpr uint32_t DT_US_RAW    = 1000000UL / (uint32_t)FS_HZ;
static constexpr uint32_t DT_US        = (DT_US_RAW == 0 ? 1000u : DT_US_RAW);
static constexpr uint16_t DT_US_DIV32  = (DT_US >= 32u ? (DT_US / 32u) : 1u);

static constexpr int      MAG_RATE_DIV = 10;      // 100 Hz mag from 1 kHz loop
static_assert(MAG_RATE_DIV > 0, "MAG_RATE_DIV must be > 0");

static constexpr float    G0              = 9.80665f;
static constexpr float    ACC_LSB_PER_G   = 1000.0f; // (m/s^2)*1000
static constexpr float    GYRO_LSB_PER_DPS= 16.0f;   // dps * 16
static constexpr float    MAG_LSB_PER_mG  = 1.0f;    // mG

static constexpr uint16_t STILL_SAMPLES_REQUIRED = 300; // ~0.3 s @ 1 kHz

// BLE notify chunk size
static constexpr size_t   CHUNK_MAX = 160;

// BLE UUIDs
static constexpr const char* SVC_UUID  = "c4b30001-2c28-49df-8f23-0c4d2c2af001";
static constexpr const char* META_UUID = "c4b30002-2c28-49df-8f23-0c4d2c2af002"; // Read
static constexpr const char* DATA_UUID = "c4b30003-2c28-49df-8f23-0c4d2c2af003"; // Notify
static constexpr const char* CTRL_UUID = "c4b30004-2c28-49df-8f23-0c4d2c2af004"; // Write
static constexpr const char* LOG_UUID  = "c4b30005-2c28-49df-8f23-0c4d2c2af005"; // Notify


// Minimum free bytes required to start a new recording.
// Minimum free bytes required before starting a new recording.
// Bump this high enough to avoid index/fragmentation failures.
static constexpr size_t MIN_FREE_TO_START = 200 * 1024;      // was 64 KB

// When a short-write happens, try to reclaim to this level.
static constexpr size_t MIN_FREE_AFTER_SHORT_WRITE = 256 * 1024;

// If open() still fails, we’ll keep deleting until we can create a tiny probe file.
static constexpr int MAX_DELETE_RETRIES_ON_OPEN_FAIL = 8;

// --- Throw detection thresholds & guards ---
// Start only if motion exceeds these AND is sustained:
static constexpr float    START_MIN_OMG_RAD_S      = 2.8f;   // was ~1.5; 2.5 rad/s ≈ 143 °/s
static constexpr float    START_MIN_DELTA_G_MPS2   = 1.8f;   // was ~1.0; 1.8 m/s^2 ≈ 0.18 g
static constexpr uint16_t START_DEBOUNCE_SAMPLES   = 40;     // require ~40 ms above threshold at 1 kHz

static constexpr float END_OMG_RAD_S          = 0.55f;  // below this is "still"
static constexpr float END_ACC_DEV_MPS2       = 0.45f;  // |acc-1g|
static constexpr uint16_t END_STILL_SAMPLES   = 350;    // ~0.35 s

// Discard very short recordings (frames @ 1 kHz)
static constexpr uint16_t MIN_THROW_FRAMES         = 800;    // 300 ≈ 300 ms minimum duration :: 1 frame = approx. 1 ms
static constexpr uint32_t REARM_COOLDOWN_MS   = 300;    // avoid instant re-trigger





// BLE pacing (tuned for Windows/Chrome + Web Bluetooth)
static constexpr uint32_t BLE_BASE_DELAY_MS = 12;  // small delay between packets
static constexpr uint32_t BLE_YIELD_EVERY  = 10;   // every N packets, pause a bit more
static constexpr uint32_t BLE_YIELD_MS     = 25;   // that longer pause
static constexpr uint8_t  BLE_NOTIFY_RETRIES = 3;  // retry notify if stack busy
