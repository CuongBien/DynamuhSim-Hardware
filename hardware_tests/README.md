# Standalone motor sequence

Environment `motor-sequence` is an alternative firmware, not a command or mode in the main firmware. It inherits the existing ESP32-S3 board/framework/compiler configuration, compiles only `motor_sequence.cpp` and the existing `src/drivers/motor_driver.cpp`, and initializes no Wi-Fi/HTTP/IMU or external libraries. Test-only encoder support is disabled until both hardware confirmations below are set. The small build script follows [PlatformIO's external-source mechanism](https://docs.platformio.org/en/stable/scripting/examples/external_sources.html). Host tests are excluded from the ESP32 build.

Default `pio run` still selects `esp32-s3-devkitc-1`. Main firmware sources and `MOTOR_OUTPUT_ENABLED=false` are unchanged. The standalone sketch deliberately calls MotorDriver only after a local START; changing the main firmware's disarm flag is unnecessary for this test.

## Before START

Verify a suitable motor supply, its limits and polarity, common GND, logic compatibility, L298N enable connections/jumpers and an accessible motor power cut switch. Secure the robot with all wheels clear of the floor. This patch does not verify the actual supply, wiring or electrical levels. Do not change the wiring or GPIO to run the sketch.

| Order | Wheel | EN | IN1 | IN2 |
|---|---|---|---|---|
| 1 | FR | 12 | 4 | 5 |
| 2 | RR | 13 | 6 | 7 |
| 3 | FL | 14 | 8 | 9 |
| 4 | RL | 15 | 10 | 11 |

Per-wheel inversion comes directly from `Config::MOTOR_CONFIGS` and is printed as `invert=true/false`. Logical direction stays fixed throughout the sequence; physical direction follows the existing inversion and wiring. This is an individual motor test, not robot movement/kinematics.

## Build and manually upload later

From the project root:

```bash
~/.platformio/penv/bin/pio run -e motor-sequence -j 1
~/.platformio/penv/bin/pio run -e motor-sequence -t upload --upload-port /dev/ttyACM1
```

The upload command is for the operator to run later. Close any Serial Monitor first and check the actual device port if USB reconnects. No filesystem upload is required.

After manually uploading, use a Serial terminal at **115200 baud** (for example, `pio device monitor --port /dev/ttyACM1 --baud 115200`). The implementation/testing task does not run this monitor or upload.

- Boot prints `BOOT STOPPED` and `WAITING START`. All motors are stopped; no automatic run.
- Send **START + Enter**, using CR, LF or CRLF. Exactly one sequence runs: FR → RR → FL → RL.
- Each wheel: FAST 70% for 2 s → SLOW 35% for 2 s → STOP for 2 s → FAST 70% for 2 s → STOP for 2 s. Total nominal duration is 40 s plus loop/logging overhead. Outputs are disabled before switching wheels.
- Send **STOP + Enter** or the byte **!** to abort. Firmware handles `!` without a line terminator; some terminal input modes may buffer characters until Enter. Outputs are stopped before printing `ABORTED`, then the sketch returns to `WAITING START`.
- START received during a run is ignored, not queued. Buffered START commands after an abort are discarded. A fresh START after returning to idle runs from FR again. Completion prints `TEST COMPLETE`; no automatic repeat.
- A motor initialization or output-exclusivity fault keeps outputs stopped and disables START until reset.

`FAST_PERCENT`, `SLOW_PERCENT`, `STEP_MS` and the `STEPS` array near the top of `motor_sequence.cpp` are the adjustment points. PWM uses the existing 8-bit scale: 70% → 178/255 and 35% → 89/255 (integer rounding down). These percentages are duty requests, not measured RPM. Logs show wheel, GPIO, inversion, logical direction, phase, duty, signed PWM written and phase duration.

There is no network heartbeat dependency for this finite local test. Timing uses unsigned `millis()` differences, STOP processing precedes state advancement and the loop yields for 1 ms. System watchdog configuration is not disabled or changed. Serial must be able to deliver STOP/!; disconnection is not a STOP command. Use the power cut for an emergency.

## Return to the main firmware

Building alone does not change whatever firmware is already on ESP32. If the test was manually uploaded, upload the main environment again to restore its behavior:

```bash
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -j 1
~/.platformio/penv/bin/pio run -e esp32-s3-devkitc-1 -t upload --upload-port /dev/ttyACM1
```

## Host verification (no ESP32 access)

```bash
g++ -std=c++17 -Wall -Wextra -Werror -pedantic \
  -I hardware_tests/host -I include \
  hardware_tests/host/test_motor_sequence.cpp src/drivers/motor_driver.cpp \
  -o /tmp/dynamuhsim-motor-sequence-test
timeout 10 /tmp/dynamuhsim-motor-sequence-test
```

The test executes the actual sketch setup/loop with fake Serial, GPIO and clock, checking all 20 phase deadlines, exact FR/RR/FL/RL order, each intermediate PWM write (at most one nonzero motor), boot STOP, aborts, ignored/unqueued START, no automatic repeat and `millis()` rollover. It does not verify electrical PWM, real watchdog timing, rotation, load or supply safety.

## Optional encoder check: default DISABLED

`encoder_config.h` is the single source for the provisional mapping used by this test:

| Wheel | A | B | Unverified items |
|---|---|---|---|
| FR | 35 | 36 | Actual module memory allocation, wiring and A/B voltage/output type |
| RR | 37 | 38 | Actual module memory allocation, wiring and A/B voltage/output type |
| FL | 1 | 2 | Board wiring, A/B voltage/output type |
| RL | 18 | 21 | Board wiring, A/B voltage/output type |

The table has no overlaps with the configured motor GPIO or reserved SDA16/SCL17. A compile-time check rejects duplicates and these known conflicts. This is not proof that the pins are available on the actual module. PlatformIO currently selects `esp32-s3-devkitc-1`; that ID is a build setting and does not identify the physical module's flash/PSRAM variant. [Espressif documents GPIO35–37 as unavailable on relevant Octal-memory modules](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.0.html). Check the actual module marking and its schematic/datasheet before using them. No replacement GPIO has been selected.

Keep both defaults at **0** until verified:

```cpp
#define DYNAMUHSIM_TEST_ENCODER_GPIO_CONFIRMED 0
#define DYNAMUHSIM_TEST_ENCODER_LEVELS_CONFIRMED 0
```

Only after confirming module pin availability/wiring AND safe A/B signal levels/output type, change both to **1** in `hardware_tests/encoder_config.h`, then rebuild/upload the test environment yourself. This never enables encoder support in the main firmware, whose config remains unchanged. With either flag 0, the sketch performs **no encoder pinMode, digitalRead or interrupt attachment**. Motor testing still works; `ENCODER` reports DISABLED and the needed confirmations.

Do not infer GPIO-safe levels from a 5-V encoder supply. Identify whether A/B are push-pull, open-collector or another output, measure levels relative to the shared ground and verify compatibility with the actual ESP32-S3 hardware before connecting/enabling. Inputs use `INPUT` only, with no automatically enabled pull-up/down. Any required biasing/level conversion must be verified externally; it is not configured by this patch. GPIO HIGH or LOW alone does not establish encoder health.

Commands at Serial 115200, each followed by Enter except `!`:

- **ENCODER**: stop every motor, cancel the sequence and enter manual-check mode. Rotate each wheel by hand. START is rejected in this mode, including when encoders are disabled.
- **ZERO**: atomically reset all signed/valid/invalid counters to zero using current A/B as the initial state; also reset log baselines. Accepted only when the motor sequence is stopped. If running, send STOP first. Disabled encoders remain untouched.
- **STOP** or **!**: stop all motors and cancel the sequence. ENCODER mode remains active, so START still cannot energize motors.
- **MOTOR**: stop all outputs and return to motor-test mode. A separate fresh **START** runs the original FR → RR → FL → RL sequence. No queued START is replayed.

After enabling, CHANGE interrupts on both A and B implement **x4** quadrature. Positive order is `00 → 01 → 11 → 10 → 00`, reverse is negative. Signed count is observed A/B transitions, not revolutions, and is independent of the motor command or motor inversion. Both-bit changes increment invalid transitions without inventing a direction; repeated states increment neither counter. ISR is short with no Serial, delay or allocation; a shared critical-section lock protects ISR updates, snapshots and ZERO. High edge rates, noise and missed interrupts can affect counts, so compare against real signals before treating counts as calibrated measurements.

Every 500 ms, one line per wheel reports current A/B, cumulative signed count, signed delta since the preceding log, cumulative valid/invalid transitions, mode/phase, actual window duration and RPM. Printing does not reset counters. At each completed FAST/SLOW/STOP phase, `ENC_PHASE` reports its own delta/count quality. A powered phase with no valid edges prints the requested wiring/source/GPIO diagnostic; it does not diagnose a failed encoder. A net-zero signed delta with valid edges is not treated as no pulses. STOP phases permit coast-down counts.

`COUNTS_PER_OUTPUT_REVOLUTION=0` is unverified and prints **RPM=N/A**. Set a nonzero value only after verifying counts for **one output-shaft revolution after the gearbox, with this x4 decoding**. Do not substitute an unverified encoder PPR, gear ratio or value guessed from GA25. Once verified/configured, RPM uses signed delta divided by the actual log interval and that count value.

Illustrative log fields (not injected runtime data):

```text
ENC wheel=FR A=0 B=0 signed_count=120 delta_count=40 valid_transitions=120 invalid_transitions=0 phase=MANUAL window_ms=500 RPM=N/A
ENC_PHASE wheel=FR phase=FAST delta_count=0 valid_delta=0 invalid_delta=0
NO_ENCODER_PULSES: kiểm tra dây, nguồn, GPIO và encoder
ENC_PHASE wheel=FR phase=STOP delta_count=12 valid_delta=12 invalid_delta=0
```

Additional bounded host checks:

```bash
g++ -std=c++17 -Wall -Wextra -Werror -pedantic \
  hardware_tests/host/test_quadrature.cpp -o /tmp/dynamuhsim-quadrature
timeout 10 /tmp/dynamuhsim-quadrature
g++ -std=c++17 -Wall -Wextra -Werror -pedantic \
  -DDYNAMUHSIM_TEST_ENCODER_GPIO_CONFIRMED=1 \
  -DDYNAMUHSIM_TEST_ENCODER_LEVELS_CONFIRMED=1 \
  -I hardware_tests/host -I include \
  hardware_tests/host/test_motor_sequence.cpp src/drivers/motor_driver.cpp \
  -o /tmp/dynamuhsim-sequence-enabled
timeout 10 /tmp/dynamuhsim-sequence-enabled
```

Those `-D` confirmations apply only to the host simulation command; they do not change the ESP32 configuration. Tests check all 16 state pairs, both directions, repeated/invalid transitions, manual-mode output lock, ZERO, non-resetting log deltas, no-pulse diagnostics and STOP coast-down. Physical GPIO/voltage/memory safety and real ISR timing remain unverified.

Validation for the encoder addition: quadrature host test PASS; actual-sketch host tests with encoder disabled and with both host-only confirmations enabled PASS. A single `pio run -e motor-sequence -j 1` succeeded in 5.08 s with safe encoder-disabled defaults: RAM 22,408 bytes, flash 335,545 bytes. No upload, Serial Monitor, live motor command or physical encoder test was run. An enabled ESP32 build and electrical/ISR-rate checks require the operator's hardware confirmations first.

Files for this addition: `motor_sequence.cpp` (mode commands and phase integration), `encoder_config.h` (single test mapping and confirmations), `quadrature.h` (pure x4 decoder), `encoder_test.h` (ISR/atomic counters/logging), `host/Arduino.h`, `host/test_motor_sequence.cpp`, `host/test_quadrature.cpp` (host verification), and this README. The existing PlatformIO test environment needed no changes; main firmware/configuration are untouched.
