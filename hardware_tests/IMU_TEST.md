# IMU acceleration test (`imu-accel`)

This is standalone test firmware. `platformio.ini` selects exactly `hardware_tests/imu_accel.cpp` through a source filter relative to `src/`, using the normal project/library include resolution. It inherits the existing ESP32-S3 Arduino board/compiler configuration and pins SparkFun ICM-20948 to **1.3.2**; it does not need ArduinoJson or new dependencies. Default/main firmware and the existing motor/encoder test are unchanged.

On boot, all existing motor EN pins are configured LOW first, then IN1/IN2 LOW. No LEDC/PWM, MotorDriver, network, HTTP/web, encoder, or IMU interrupt wire is initialized. Only Serial 115200, Wire and the ICM-20948 are used. Normal watchdog configuration is retained.

## Wiring and assumptions

- SDA remains GPIO16, SCL GPIO17, with the existing VCC/GND wiring. No GPIO, wire or supply level is changed by this test.
- Identify the actual breakout and its voltage/logic limits before powering or reconnecting it. A bare ICM-20948 and a breakout with regulators/level translation do not necessarily accept the same supply or pull-up levels. Do not assume the existing supply, SDA/SCL pull-ups or logic levels are safe.
- Check common ground, SDA/SCL continuity and contacts with power removed. With appropriate measurement equipment, check the actual module supply and idle SDA/SCL levels against the breakout specifications. The test does not enable additional software pull-ups or change voltage.
- The physical AD0 bias can be on the breakout even with only four external wires. Software's AD0 argument selects an address; it does not change a physical AD0 level. Do not add a wire or select a different supply just because 0x68 stopped responding.

## Build, find the port, and manually upload

From the project root:

```bash
~/.platformio/penv/bin/pio run -e imu-accel -j 1
~/.platformio/penv/bin/pio device list
```

Use the **actual USB Serial port just listed**, which may change after unplugging/reconnecting. Replace `/dev/PORT_FROM_LIST` in these commands; it is a placeholder, not a real port:

```bash
~/.platformio/penv/bin/pio run -e imu-accel -j 1 -t upload --upload-port /dev/PORT_FROM_LIST
~/.platformio/penv/bin/pio device monitor -e imu-accel --port /dev/PORT_FROM_LIST --baud 115200
```

Close any monitor before upload. No filesystem upload is required. These upload/monitor commands are for the operator to run later; the implementation check builds only. Test firmware starts sensing automatically after boot; it has no motor START command.

To restore the main firmware later, select `-e esp32-s3-devkitc-1` when uploading. To restore motor/encoder test firmware, select `-e motor-sequence`. Changing environments or building alone does not replace firmware already running on the ESP32.

## What the test verifies

Wire is initialized **once per boot**, SDA16/SCL17, 100 kHz, transaction timeout 20 ms. Initial power settling uses a 100-ms millis schedule. Both candidate addresses are probed every retry pass, 0x68 before 0x69. ACK alone never authorizes sensor setup.

For each ACK, the test explicitly writes bank 0 via REG_BANK_SEL (`0x7F`), points to WHO_AM_I (`0x00`) with a repeated start, and requests exactly one byte. Probe output separates address ACK/endTransmission status, bank write status/queued bytes, register-pointer status/queued bytes, requestFrom's returned length, actual bytes drained and the identity value. `tx=-1` means that stage was not attempted. `WHO_AM_I=UNAVAILABLE` means no byte was read; it is never represented as a fabricated 0x00. An actual received 0x00 prints 0x00 but remains invalid. Only complete successful transactions with exactly one actual byte equal to 0xEA pass.

After a valid raw identity, SparkFun is bound with `begin(Wire, address == 0x69)`: the argument is a **boolean AD0 bit**, not the full I2C address. The optional AD0 GPIO remains unused. Library ID reads are checked separately; raw bank accesses are not mixed into an active library session, avoiding a stale library bank cache.

SparkFun 1.3.2's `begin()` attempts magnetometer startup and contains its own bounded internal delays/retries. This test leaves the dependency unchanged. If begin is incomplete but a fresh primary ID is valid, it attempts an independently checked accel/gyro setup. It performs a checked reset, schedules the reset settling for 50 ms with millis (no user-code blocking reset delay), wakes the device, selects continuous accel/gyro at +/-2g and +/-250 deg/s, bypasses DLPF and disables the auxiliary I2C master. Magnetometer values are not reported or required.

The test polls `dataReady()` every 20 ms. It requires successful data-ready and getAGMT statuses before reading any axes. `accX/Y/Z()` output is **mg**: multiply by `9.80665 / 1000` to report m/s². Gyroscope output is degrees/second. The acceleration magnitude is calculated from the three actual axes; gravity is not subtracted. At rest, the norm commonly approaches 9.81 m/s², subject to bias and calibration.

Fresh sample lines are limited to one per 200 ms (5 Hz); discarded intermediate samples are not reprinted later. An I2C/read/configuration failure clears the read state and prints sample unavailable. No-data-ready is allowed briefly, then a 1000-ms no-new-sample condition triggers retry. Sensor retries are spaced 2000 ms from the preceding failure, not a tight begin loop. A failed Wire initialization requires checking/resetting the board; Wire.begin is not repeatedly called. The loop yields for 1 ms and does not disable watchdogs.

Primary sources checked for the implementation:

- [TDK ICM-20948 datasheet](https://invensense.tdk.com/wp-content/uploads/2024/03/DS-000189-ICM-20948-v1.6.pdf): bank selection, WHO_AM_I and identity.
- [SparkFun 1.3.2 API](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary/blob/v1.3.2/src/ICM_20948.h): AD0 argument and axis units.
- [SparkFun 1.3.2 implementation](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary/blob/v1.3.2/src/ICM_20948.cpp): begin startup, error statuses and conversion behavior.

## Try it manually

1. Leave the sensor still on a stable surface; inspect `[PROBE]`, library identity and `[IMU][READY]` before interpreting data.
2. With valid `[ACCEL]` lines, observe Ax/Ay/Az and `norm`. One axis can be near +/-9.81 when aligned vertically; other axes may be near zero depending on orientation and bias.
3. Gently tilt about each axis and turn over. Gravity should redistribute across the axes and signs can reverse, while the norm at rest stays near 9.81. Do not expect it to remain constant while shaking or accelerating the sensor.
4. If sample errors appear, interpret only later fresh, successful lines; the test does not keep printing old measurements through failures.

Illustrative success fields (examples only, never injected runtime values):

```text
[PROBE] addr=0x68 ACK=YES ack_tx=0 bank_tx=0 bank_queued=2 reg_tx=0 reg_queued=1 requested=1 reported=1 bytes_read=1 WHO_AM_I=0xEA valid=true (expected 0xEA; tx=-1 means not attempted)
[IMU] SparkFun begin addr=0x68 AD0=0 status=0 detail=All is well.
[IMU][READY] addr=0x68 accel=+/-2g gyro=+/-250dps; magnetometer not required or reported
[ACCEL] ms=1234 Ax=0.020 Ay=-0.040 Az=9.800 norm=9.800 m/s^2 Gx=0.010 Gy=-0.020 Gz=0.030 deg/s status=OK fresh=true
```

Illustrative failure fields:

```text
[PROBE] addr=0x68 ACK=NO ack_tx=2 bank_tx=-1 bank_queued=0 reg_tx=-1 reg_queued=0 requested=1 reported=0 bytes_read=0 WHO_AM_I=UNAVAILABLE valid=false (expected 0xEA; tx=-1 means not attempted)
[PROBE] addr=0x69 ACK=YES ack_tx=0 bank_tx=0 bank_queued=2 reg_tx=0 reg_queued=1 requested=1 reported=0 bytes_read=0 WHO_AM_I=UNAVAILABLE valid=false (expected 0xEA; tx=-1 means not attempted)
[IMU][ERROR] sample=UNAVAILABLE reason=neither address has a valid identity read; retry in 2000 ms; no stale axes published
```

## Next checks by failure stage

| Observation | Next check |
|---|---|
| Wire initialization fails | Verify board/runtime configuration and fixed pins; reset after checking. No sensor data is attempted. |
| Both addresses fail ACK | Inspect power/GND, SDA/SCL continuity/swaps, contacts, pull-up voltage and breakout address bias. Do not assume a dead sensor. |
| ACK at 0x69 but bank/pointer write fails | Inspect transaction status and capture the address/register writes; verify the responding device and bus electrical integrity. |
| ACK and writes succeed but reported/actual bytes are short | Capture the repeated-start/read transaction, supply stability, pull-ups and rise times; compare short-read timing to the transaction timeout. |
| One actual byte read but ID is not 0xEA | Confirm bank-select write and actual device/breakout identity; 0x00 is not accepted as ICM-20948. |
| Primary ID valid, begin fails | Look at checked accel/gyro setup results. A magnetometer/startup problem need not prevent acceleration, but not every begin failure is necessarily a magnetometer fault. |
| dataReady/getAGMT fails or no new samples for 1 s | Check the named operation, bus/supply stability and signal capture; no old axes are re-used as fresh readings. |

`Data Underflow` by itself does not identify a failed chip, wrong supply or wrong GPIO. Electrical levels, breakout type, actual identity and real acceleration remain hardware checks, not build-test conclusions.

## Build result

Exactly one `pio run -e imu-accel -j 1` was run and succeeded in 46.83 s: RAM 23,728/327,680 bytes (7.2%), flash 381,954/3,342,336 bytes (11.4%). The build compiled the standalone source and pinned SparkFun 1.3.2, not the project main or motor/encoder test. Framework SPI code is a library dependency; the sketch never calls SPI.begin. No upload, Serial Monitor, live motor command or hardware sensing was performed. This validates compilation, not the actual sensor, wiring, power or measurements.

Files added/changed for this test: `platformio.ini` (new `imu-accel` environment), `hardware_tests/imu_accel.cpp` (standalone test), and this document. Existing firmware/configuration and motor/encoder-test files are unchanged.
