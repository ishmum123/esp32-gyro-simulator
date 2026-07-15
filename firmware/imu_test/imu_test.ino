/*
 * imu_test.ino  --  standalone MPU6050/GY-521 sanity-test sketch (ESP32-S3).
 * ===========================================================================
 * Streams raw IMU readings over USB serial. Used together with
 * viewer/imu_viewer.py to get a live 3D attitude display.
 *
 * Output modes (set before compiling):
 *   PLOTTER 0  ->  human-readable labelled lines (use Serial Monitor)
 *   PLOTTER 1  ->  CSV with header comment (use Arduino Serial Plotter)
 *
 * DO NOT FLASH while props are attached: this sketch does NOT drive motors.
 *
 * Targets:
 *   ESP32-S3  FQBN: esp32:esp32:esp32s3:CDCOnBoot=cdc
 *   Classic   FQBN: esp32:esp32:esp32
 *   Pin map switches automatically via config.h target conditional.
 * ===========================================================================
 */

// ---------------------------------------------------------------------------
// Output-mode switch: 0 = human-readable, 1 = Serial Plotter CSV.
// ---------------------------------------------------------------------------
#define PLOTTER 0

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "config.h"
#include "mpu6050.h"

// ---------------------------------------------------------------------------
// Timing.
// ---------------------------------------------------------------------------
static const uint32_t LOOP_HZ          = 20;              // 20 Hz print rate
static const uint32_t LOOP_PERIOD_MS   = 1000 / LOOP_HZ; // 50 ms
static const int      READ_FAULT_LIMIT = 5;               // re-scan after N faults

// ---------------------------------------------------------------------------
// Globals.
// ---------------------------------------------------------------------------
static MPU6050 imu;
static bool    imu_ok = false;

// ---------------------------------------------------------------------------
// i2c_scan -- print every ACK address on the bus; returns number found.
// Uses Wire.setTimeOut to avoid infinite hangs on stuck SDA/SCL.
// ---------------------------------------------------------------------------
static int i2c_scan() {
  Wire.setTimeOut(10);  // 10 ms per address probe
  int found = 0;
  Serial.println("[scan] I2C bus scan...");
  for (uint8_t addr = 1; addr < 127; ++addr) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      Serial.printf("[scan]   ACK at 0x%02X", addr);
      if (addr == 0x68 || addr == 0x69) Serial.print("  <-- MPU6050/6500");
      if (addr == 0x70)                  Serial.print("  <-- MPU6500 clone");
      Serial.println();
      ++found;
    }
  }
  if (found == 0) {
    Serial.println("[scan]   no devices found -- check SDA/SCL wiring and 3.3 V power");
  } else {
    Serial.printf("[scan]   %d device(s) found\n", found);
  }
  return found;
}

// ---------------------------------------------------------------------------
// try_init_imu -- Wire.begin + MPU6050::begin.  On failure reads WHO_AM_I
// directly so MPU6500/9250 clones (0x70/0x73/0x71) are diagnosable.
// ---------------------------------------------------------------------------
static bool try_init_imu() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);

  if (!imu.begin()) {
    // Read WHO_AM_I directly to identify unexpected chip variants.
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(0x75);  // MPU_REG_WHO_AM_I
    Wire.endTransmission(false);
    uint8_t who = 0xFF;
    if (Wire.requestFrom((int)MPU_I2C_ADDR, 1) == 1) {
      who = Wire.read();
    }
    Serial.printf("[imu] begin() failed -- WHO_AM_I = 0x%02X "
                  "(expected 0x68 or 0x72; 0x70/0x73/0x71 = MPU6500/9250 clone; "
                  "0xFF = no response)\n", who);
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // Wait up to 3 s for USB CDC to enumerate (S3 native USB).  The CDC port
  // is not available before the host sets it up, so early prints would be
  // silently lost without this delay.
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("==========================================================");
  Serial.println(" imu_test  --  MPU6050/GY-521 sanity check");
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  Serial.println(" Target : ESP32-S3");
#else
  Serial.println(" Target : ESP32 (classic)");
#endif
  Serial.printf(" I2C    : SDA=GPIO%d  SCL=GPIO%d  addr=0x%02X  %lu Hz\n",
                PIN_I2C_SDA, PIN_I2C_SCL, (unsigned)MPU_I2C_ADDR,
                (unsigned long)I2C_FREQ_HZ);
  Serial.println("==========================================================");
  Serial.println();

  // --- I2C bus scan BEFORE touching the driver. ----------------------------
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
  int devs = i2c_scan();
  Serial.println();

  if (devs == 0) {
    Serial.println("[init] WARNING: no I2C device found -- continuing anyway "
                   "(will retry scan after each read-fault burst).");
  }

  // --- Initialise MPU6050. -------------------------------------------------
  imu_ok = try_init_imu();
  if (!imu_ok) {
    Serial.println("[init] IMU init failed -- loop will keep retrying.");
    return;
  }
  Serial.println("[init] MPU6050 OK.");

  // --- Gyro calibration. ---------------------------------------------------
  Serial.println("[cal]  Keep the board FLAT and MOTIONLESS for gyro calibration...");
  if (!imu.calibrateGyro()) {
    Serial.println("[cal]  Calibration FAILED (board moved every attempt). "
                   "Continuing uncalibrated -- gyro drift will be present.");
  }

  // --- Print header for chosen output mode. --------------------------------
  Serial.println();
#if PLOTTER
  // Arduino Serial Plotter expects "key:value,key:value\n" or CSV with a
  // comment header.
  Serial.println("# roll_deg/s pitch_deg/s yaw_deg/s ax_m/s2 ay_m/s2 az_m/s2 roll_est_deg pitch_est_deg");
#else
  Serial.println("  [gyro deg/s]           [accel m/s^2]        [accel-only tilt]");
  Serial.println("  roll   pitch   yaw    |   ax     ay     az  |  roll_deg  pitch_deg");
  Serial.println("  --------  --------  --------  --------  --------  --------  --------  --------");
#endif
}

// ---------------------------------------------------------------------------
// loop
// ---------------------------------------------------------------------------
void loop() {
  static uint32_t next_ms    = 0;
  static int      fault_cnt  = 0;
  static int      loop_count = 0;

  uint32_t now = millis();
  if (now < next_ms) return;
  next_ms = now + LOOP_PERIOD_MS;

  // --- If IMU never started (or faulted out), retry init. -----------------
  if (!imu_ok) {
    // Throttle retry messages to once per second.
    if (loop_count % LOOP_HZ == 0) {
      Serial.println("[init] Retrying IMU init...");
      Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
      i2c_scan();
      imu_ok = try_init_imu();
      if (imu_ok) {
        Serial.println("[init] IMU recovered.  Re-calibrating...");
        imu.calibrateGyro();
      }
    }
    ++loop_count;
    return;
  }

  // --- Read one sample. ---------------------------------------------------
  float gyro[3], accel[3];
  if (!imu.read(gyro, accel)) {
    ++fault_cnt;
    Serial.printf("[fault] I2C read error (%d/%d)\n", fault_cnt, READ_FAULT_LIMIT);
    if (fault_cnt >= READ_FAULT_LIMIT) {
      Serial.println("[fault] Too many consecutive faults -- rescanning bus...");
      Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ_HZ);
      i2c_scan();
      imu_ok = try_init_imu();
      fault_cnt = 0;
    }
    ++loop_count;
    return;
  }
  fault_cnt = 0;

  // --- Accel-only complementary-free roll/pitch (no gyro integration). ----
  // Useful to sanity-check axis orientation and sign.
  // roll  = atan2(ay, az)
  // pitch = atan2(-ax, sqrt(ay^2 + az^2))
  const float RAD2DEG = 180.0f / (float)M_PI;
  float roll_est  = atan2f(accel[1], accel[2]) * RAD2DEG;
  float pitch_est = atan2f(-accel[0],
                           sqrtf(accel[1] * accel[1] + accel[2] * accel[2])) * RAD2DEG;

  // Gyro from rad/s to deg/s for readability.
  float groll  = gyro[0] * RAD2DEG;
  float gpitch = gyro[1] * RAD2DEG;
  float gyaw   = gyro[2] * RAD2DEG;

#if PLOTTER
  // CSV line -- no labels so Serial Plotter renders clean traces.
  // Order matches the header comment in setup().
  Serial.printf("%.2f %.2f %.2f %.4f %.4f %.4f %.2f %.2f\n",
                groll, gpitch, gyaw,
                accel[0], accel[1], accel[2],
                roll_est, pitch_est);
#else
  Serial.printf("  %7.2f %7.2f %7.2f   |%7.3f %7.3f %7.3f   |%8.2f %9.2f\n",
                groll, gpitch, gyaw,
                accel[0], accel[1], accel[2],
                roll_est, pitch_est);
#endif

  ++loop_count;
}
