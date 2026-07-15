# ESP32 + GY-521 Live 3D Attitude Viewer

**Pipeline:** ESP32 reads MPU6050 over I2C -> streams gyro + accel over USB serial -> Python complementary filter estimates roll/pitch/yaw -> MuJoCo renders a quadcopter model mirroring the sensor orientation in real time.

![demo description: a small quadcopter model on screen tilts as you tilt the GY-521 breakout in your hand]

Yaw accumulates gyro drift (no magnetometer). Press **R** in the window to re-zero it. Roll and pitch are accel-corrected and stay accurate at rest.

---

## Hardware needed

| Part | Approx cost |
|------|-------------|
| ESP32-S3 dev board (or classic ESP32) | ~$4 |
| GY-521 breakout (MPU6050) | ~$1 |
| USB cable + 4 dupont wires | — |

Total: ~$5.

---

## Wiring

| GY-521 pin | ESP32-S3 | Classic ESP32 |
|-----------|----------|---------------|
| VCC | 3V3 | 3V3 |
| GND | GND | GND |
| SDA | GPIO 8 | GPIO 21 |
| SCL | GPIO 9 | GPIO 22 |
| AD0 | GND (addr 0x68) | GND (addr 0x68) |

> Tie AD0 to 3V3 to use address 0x69 (update `MPU_I2C_ADDR` in `config.h`).

---

## Flashing the firmware

### Install arduino-cli and the ESP32 core (once)

```bash
# Install arduino-cli (macOS)
brew install arduino-cli

# Add the ESP32 board index
arduino-cli config init
arduino-cli config add board_manager.additional_urls \
  https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json

# Install the core
arduino-cli core update-index
arduino-cli core install esp32:esp32
```

### Compile and flash

**ESP32-S3** (CDCOnBoot=cdc for native USB serial):

```bash
arduino-cli compile \
  --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc \
  firmware/imu_test

arduino-cli upload \
  --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc \
  --port /dev/cu.usbmodemXXXX \
  firmware/imu_test
```

**Classic ESP32** (WROOM-32 etc.):

```bash
arduino-cli compile \
  --fqbn esp32:esp32:esp32 \
  firmware/imu_test

arduino-cli upload \
  --fqbn esp32:esp32:esp32 \
  --port /dev/cu.usbserial-XXXX \
  firmware/imu_test
```

After flashing, open the Serial Monitor at 115200 baud. You should see an I2C scan and then a stream of labelled rows.

---

## Python setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

---

## Running the viewer

```bash
# Auto-detect default port (macOS: /dev/cu.usbmodem101)
python viewer/imu_viewer.py

# Specify port explicitly
python viewer/imu_viewer.py --port /dev/cu.usbmodemXXXX

# Probe N seconds of serial data, print summary, no window
python viewer/imu_viewer.py --probe 5

# Headless self-test (no device needed)
python viewer/imu_viewer.py --selftest
```

### Keys

| Key | Action |
|-----|--------|
| R | Re-zero yaw |
| ESC | Quit |

---

## Troubleshooting

**No I2C device found** — check SDA/SCL wiring and that 3V3 (not 5V) powers the module. Run the Serial Monitor to see the I2C bus scan output.

**WHO_AM_I clone values** — some GY-521 clones carry an MPU6500 die that responds with 0x70 or 0x73 instead of 0x68. The sketch prints the raw WHO_AM_I value; if it is not 0x68 or 0x72 the driver will not initialise. The `begin()` check in `mpu6050.h` can be relaxed to accept your chip's value if needed.

**macOS port names** — ESP32-S3 with CDCOnBoot=cdc shows as `/dev/cu.usbmodemXXXX`; classic ESP32 via CP2102/CH340 shows as `/dev/cu.usbserial-XXXX`. List all ports: `ls /dev/cu.*`.

**Yaw drifts** — expected. The complementary filter integrates gyro for yaw (no magnetometer to correct heading). Press R to re-zero when it wanders too far.

---

## Project layout

```
firmware/imu_test/
  imu_test.ino   -- Arduino sketch (streams IMU over USB serial)
  config.h       -- I2C pins, MPU settings (trimmed from drone firmware)
  mpu6050.h      -- raw-register MPU6050 I2C driver

viewer/
  imu_viewer.py  -- serial reader + complementary filter + MuJoCo renderer
  attitude.py    -- complementary filter (extracted from companion-rover/flight.py)
  quad.xml       -- MuJoCo quad model (kinematic display only)

requirements.txt
LICENSE          -- MIT
```
