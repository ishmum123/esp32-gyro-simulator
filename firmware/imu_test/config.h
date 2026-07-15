/*
 * config.h  --  IMU settings for the imu_test sketch (ESP32 + GY-521/MPU6050).
 * ===========================================================================
 * Trimmed from the companion-rover flight firmware config. Keeps only what
 * mpu6050.h and the imu_test sketch need: I2C pins, bus frequency, MPU I2C
 * address, full-scale ranges + LSB scales, DLPF config, gyro-cal constants,
 * axis remap, and gravity.
 *
 * The correct pin block (S3 vs classic ESP32) is selected automatically by
 * the board you pick in the Arduino IDE / arduino-cli FQBN:
 *   ESP32-S3  ->  CONFIG_IDF_TARGET_ESP32S3 defined  -> SDA=8, SCL=9
 *   Classic   ->  not defined                         -> SDA=21, SCL=22
 * ===========================================================================
 */
#pragma once

#include <Arduino.h>  // fixed-width types + sdkconfig (CONFIG_IDF_TARGET_* macros)

// ===========================================================================
// PIN MAP  (target-conditional: ESP32-S3 vs classic ESP32)
// ===========================================================================
#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3: GPIO8/9 are the common S3 I2C defaults.
static const int PIN_I2C_SDA  = 8;
static const int PIN_I2C_SCL  = 9;
#else
// Classic ESP32 (ESP32-WROOM-32): default Wire pins.
static const int PIN_I2C_SDA  = 21;
static const int PIN_I2C_SCL  = 22;
#endif

static const uint32_t I2C_FREQ_HZ = 400000;  // 400 kHz fast-mode

// ===========================================================================
// MPU6050
// ===========================================================================
static const uint8_t MPU_I2C_ADDR = 0x68;   // AD0 low. 0x69 if AD0 high.

// GYRO_CONFIG FS_SEL: 0=+/-250, 1=+/-500, 2=+/-1000, 3=+/-2000 deg/s.
static const uint8_t MPU_GYRO_FS_SEL      = 2;        // +/-1000 deg/s
static const float   MPU_GYRO_LSB_PER_DPS = 32.8f;    // datasheet, FS_SEL=2

// ACCEL_CONFIG AFS_SEL: 0=+/-2, 1=+/-4, 2=+/-8, 3=+/-16 g.
static const uint8_t MPU_ACCEL_FS_SEL      = 1;        // +/-4 g
static const float   MPU_ACCEL_LSB_PER_G   = 8192.0f;  // datasheet, AFS_SEL=1

// On-chip digital low-pass filter (CONFIG register DLPF_CFG, 0..6).
// 3 = 42 Hz gyro / 44 Hz accel bandwidth.
static const uint8_t MPU_DLPF_CFG = 3;

static const float GRAVITY = 9.81f;         // m/s^2

// Gyro bias calibration at boot.
static const int   GYRO_CAL_SAMPLES     = 2000;
static const float GYRO_CAL_MAX_DPS_DEV = 2.0f;
static const int   GYRO_CAL_MAX_TRIES   = 10;

// IMU AXIS -> BODY FRAME remap (identity default: chip flat, +X fwd, +Y left,
// +Z up). If a sign-check shows an axis inverted or swapped, fix it here.
static const int   AXIS_ROLL_SRC  = 0;  static const float AXIS_ROLL_SIGN  = +1.0f;
static const int   AXIS_PITCH_SRC = 1;  static const float AXIS_PITCH_SIGN = +1.0f;
static const int   AXIS_YAW_SRC   = 2;  static const float AXIS_YAW_SIGN   = +1.0f;
static const int   AXIS_AX_SRC    = 0;  static const float AXIS_AX_SIGN    = +1.0f;
static const int   AXIS_AY_SRC    = 1;  static const float AXIS_AY_SIGN    = +1.0f;
static const int   AXIS_AZ_SRC    = 2;  static const float AXIS_AZ_SIGN    = +1.0f;
