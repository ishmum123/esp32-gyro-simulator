/*
 * mpu6050.h  --  minimal MPU6050 IMU driver (raw registers over Wire/I2C).
 * ===========================================================================
 * No external sensor library: the existing rover sketches pull in none either,
 * and Wire ships with arduino-esp32. We talk to the MPU6050 registers directly.
 *
 * Output frame matches what flight_control.h / flight.py expect:
 *   gyro[3] = (p, q, r) body angular rate in RAD/S  (roll, pitch, yaw)
 *   accel[3] = (ax, ay, az) body specific force in M/S^2, level = (0,0,+9.81)
 * after the config.h AXIS_* remap (chip frame -> body frame: +x fwd, +y left,
 * +z up).
 *
 * Full-scale ranges and LSB scales come from config.h (datasheet values).
 * ===========================================================================
 */
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "config.h"

// MPU6050 register map (subset).
static const uint8_t MPU_REG_SMPLRT_DIV   = 0x19;
static const uint8_t MPU_REG_CONFIG       = 0x1A;  // DLPF
static const uint8_t MPU_REG_GYRO_CONFIG  = 0x1B;
static const uint8_t MPU_REG_ACCEL_CONFIG = 0x1C;
static const uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;  // 14 bytes: accel,temp,gyro
static const uint8_t MPU_REG_PWR_MGMT_1   = 0x6B;
static const uint8_t MPU_REG_WHO_AM_I     = 0x75;

class MPU6050 {
 public:
  MPU6050() {
    for (int i = 0; i < 3; ++i) gyro_bias_raw_[i] = 0.0f;
    calibrated_ = false;
  }

  // Configure the sensor. Returns false if WHO_AM_I is wrong (no/bad IMU).
  // Wire.begin(...) must be called by the caller BEFORE this.
  bool begin() {
    // Wake up: clock source = PLL with X-axis gyro reference (0x01) -> more
    // stable than the internal oscillator.
    writeReg(MPU_REG_PWR_MGMT_1, 0x01);
    delay(10);

    uint8_t who = readReg(MPU_REG_WHO_AM_I);
    if (who != 0x68 && who != 0x72) {  // 0x68 typical; some clones read 0x72
      return false;
    }

    // On-chip DLPF: the vibration-tuning knob MPU_DLPF_CFG in config.h
    // (default 3 = 42 Hz gyro / 44 Hz accel bandwidth). Any DLPF_CFG 1..6 sets
    // the gyro output rate to 1 kHz internally, >= our 500 Hz loop reads.
    writeReg(MPU_REG_CONFIG, (uint8_t)(MPU_DLPF_CFG & 0x07));
    // Sample-rate divider 0 -> 1 kHz (with DLPF enabled).
    writeReg(MPU_REG_SMPLRT_DIV, 0x00);
    // Full-scale ranges (FS_SEL / AFS_SEL in bits 4:3).
    writeReg(MPU_REG_GYRO_CONFIG,  (uint8_t)(MPU_GYRO_FS_SEL  << 3));
    writeReg(MPU_REG_ACCEL_CONFIG, (uint8_t)(MPU_ACCEL_FS_SEL << 3));
    delay(10);
    return true;
  }

  // Read one sample into body-frame gyro (rad/s) and accel (m/s^2). Applies the
  // gyro bias and the config.h axis remap. Returns false on an I2C read fault.
  bool read(float gyro[3], float accel[3]) {
    uint8_t buf[14];
    if (!readBytes(MPU_REG_ACCEL_XOUT_H, buf, 14)) {
      return false;
    }

    // Big-endian int16 per axis. Layout: AX,AY,AZ, TEMP, GX,GY,GZ.
    int16_t ax_r = (int16_t)((buf[0]  << 8) | buf[1]);
    int16_t ay_r = (int16_t)((buf[2]  << 8) | buf[3]);
    int16_t az_r = (int16_t)((buf[4]  << 8) | buf[5]);
    // buf[6..7] = temperature (ignored)
    int16_t gx_r = (int16_t)((buf[8]  << 8) | buf[9]);
    int16_t gy_r = (int16_t)((buf[10] << 8) | buf[11]);
    int16_t gz_r = (int16_t)((buf[12] << 8) | buf[13]);

    // Chip-frame physical units.
    // Gyro: subtract bias (raw counts) then scale to rad/s.
    const float DEG2RAD = (float)M_PI / 180.0f;
    float g_chip[3] = {
      ((float)gx_r - gyro_bias_raw_[0]) / MPU_GYRO_LSB_PER_DPS * DEG2RAD,
      ((float)gy_r - gyro_bias_raw_[1]) / MPU_GYRO_LSB_PER_DPS * DEG2RAD,
      ((float)gz_r - gyro_bias_raw_[2]) / MPU_GYRO_LSB_PER_DPS * DEG2RAD,
    };
    // Accel: scale to g then to m/s^2 (level reads +1g on the up axis).
    float a_chip[3] = {
      (float)ax_r / MPU_ACCEL_LSB_PER_G * GRAVITY,
      (float)ay_r / MPU_ACCEL_LSB_PER_G * GRAVITY,
      (float)az_r / MPU_ACCEL_LSB_PER_G * GRAVITY,
    };

    // Chip frame -> body frame (config.h remap; identity by default).
    gyro[0] = AXIS_ROLL_SIGN  * g_chip[AXIS_ROLL_SRC];
    gyro[1] = AXIS_PITCH_SIGN * g_chip[AXIS_PITCH_SRC];
    gyro[2] = AXIS_YAW_SIGN   * g_chip[AXIS_YAW_SRC];
    accel[0] = AXIS_AX_SIGN * a_chip[AXIS_AX_SRC];
    accel[1] = AXIS_AY_SIGN * a_chip[AXIS_AY_SRC];
    accel[2] = AXIS_AZ_SIGN * a_chip[AXIS_AZ_SRC];
    return true;
  }

  // Average GYRO_CAL_SAMPLES stationary samples -> per-axis bias (raw counts).
  // Rejects the run if the board is moving (peak-to-peak beyond the stillness
  // gate) and retries up to GYRO_CAL_MAX_TRIES. Returns true on a clean, still
  // calibration; false if it never settled. Bias is stored in RAW counts so it
  // applies before scaling in read().
  bool calibrateGyro() {
    const float gate_counts = GYRO_CAL_MAX_DPS_DEV * MPU_GYRO_LSB_PER_DPS;
    for (int attempt = 1; attempt <= GYRO_CAL_MAX_TRIES; ++attempt) {
      double sum[3] = {0, 0, 0};
      int16_t mn[3] = {32767, 32767, 32767};
      int16_t mx[3] = {-32768, -32768, -32768};
      bool ioerr = false;

      for (int i = 0; i < GYRO_CAL_SAMPLES; ++i) {
        int16_t g[3];
        if (!readGyroRaw(g)) { ioerr = true; break; }
        for (int a = 0; a < 3; ++a) {
          sum[a] += g[a];
          if (g[a] < mn[a]) mn[a] = g[a];
          if (g[a] > mx[a]) mx[a] = g[a];
        }
        delay(1);  // ~1 kHz -> GYRO_CAL_SAMPLES ms total
      }
      if (ioerr) {
        Serial.println("[imu] calibration read fault -- retrying...");
        delay(200);
        continue;
      }

      // Stillness gate: peak-to-peak on any axis above the threshold means the
      // board moved -> discard and retry.
      bool still = true;
      for (int a = 0; a < 3; ++a) {
        if ((float)(mx[a] - mn[a]) > gate_counts) still = false;
      }
      if (!still) {
        Serial.printf("[imu] board not still (attempt %d) -- keep it flat and "
                      "motionless...\n", attempt);
        delay(300);
        continue;
      }

      for (int a = 0; a < 3; ++a) {
        gyro_bias_raw_[a] = (float)(sum[a] / GYRO_CAL_SAMPLES);
      }
      calibrated_ = true;
      Serial.printf("[imu] gyro calibrated: bias raw = %.1f, %.1f, %.1f\n",
                    gyro_bias_raw_[0], gyro_bias_raw_[1], gyro_bias_raw_[2]);
      return true;
    }
    return false;
  }

  bool calibrated() const { return calibrated_; }

 private:
  float gyro_bias_raw_[3];
  bool calibrated_;

  bool readGyroRaw(int16_t g[3]) {
    uint8_t buf[6];
    if (!readBytes(0x43, buf, 6)) return false;  // GYRO_XOUT_H = 0x43
    g[0] = (int16_t)((buf[0] << 8) | buf[1]);
    g[1] = (int16_t)((buf[2] << 8) | buf[3]);
    g[2] = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
  }

  void writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
  }

  uint8_t readReg(uint8_t reg) {
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);  // repeated start, keep the bus
    if (Wire.requestFrom((int)MPU_I2C_ADDR, 1) != 1) return 0xFF;
    return Wire.read();
  }

  bool readBytes(uint8_t reg, uint8_t *out, size_t n) {
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;  // NAK -> fault
    size_t got = Wire.requestFrom((int)MPU_I2C_ADDR, (int)n);
    if (got != n) return false;
    for (size_t i = 0; i < n; ++i) out[i] = Wire.read();
    return true;
  }
};
