# HTTP/session recovery and IMU diagnosis

Current patch: keep the device boot session across transient HTTP/Wi-Fi failures, stop safely, and resynchronize through the existing command endpoint. No firmware upload, real motion command, live server restart or indefinite monitor is performed by the checks below.

## Confirmed causes

- Firmware uses a 500-ms HTTP read inactivity timeout. Serial `-11` at 515–516 ms identifies a response-read timeout with scheduling overhead; a server access-log `200` does not establish that the ESP32 received the entire response in time. The supplied traces do not identify the physical source of that delay.
- Previously `invalidate()` set `sessionResetPending` whenever a synchronized link failed. The next update generated a UUID and reset telemetry sequence, including after a telemetry-only failure. Backend `poll()` then cleared cached telemetry and changed the browser epoch. This explains repeated new-session STOP handshakes and missing dashboard metadata.
- Backend previously used telemetry's 500-ms sensor/PWM freshness limit to clear IP, uptime and robot state, even while authenticated command heartbeats kept the UI online for 2000 ms.
- Frontend serialized MOVE/STOP correctly but allowed a new hold to be created while the preceding STOP was queued/in-flight. That hold captured the old epoch and could be rejected with 409 immediately after STOP.
- `MOTOR_OUTPUT_ENABLED=false` independently blocks all physical PWM. A valid FORWARD command maps to nonzero logical wheel demands, but `commandUsable(..., outputsEnabled=false, ...)` forces zero in the existing motor task. The patch keeps this setting and MotorDriver unchanged.

## Minimal changes

- Device UUID and monotonically increasing telemetry sequence now persist for the entire boot. Every communication failure still clears readiness, changes the local generation and requests STOP. Poll and telemetry errors retain separate diagnostics/reasons.
- Recovery GET uses the existing authenticated `/api/device/command?device_session=<UUID>&require_stop=true`. The optional flag clears motion and revokes the old browser epoch without deleting telemetry or changing session identity. Response JSON remains the same six fields. Failed recovery requests can safely repeat STOP; steady-state GET omits the flag. Old browser heartbeats fail epoch validation and late firmware responses fail generation/lease checks. No old MOVE is restored after recovery.
- HTTP/1.1 keep-alive, one shared socket and sequential network-task requests remain. TCP_NODELAY is applied to the connected/reused socket before the next GET/POST. Wi-Fi modem sleep is explicitly disabled and its result logged. These reduce avoidable latency, but their effect on this LAN still needs measurement. Disabling modem sleep increases radio power consumption. See [Espressif Wi-Fi power-save guidance](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-guides/wifi-driver/wifi-performance-and-power-save.html).
- Connect/read timeouts remain 300/500 ms; response body acceptance stays bounded by length 1024 and elapsed 1500 ms. Poll interval remains 75 ms, telemetry 150 ms; actual cadence includes sequential HTTP time. Exponential backoff remains 250–2000 ms. Transport timeouts do not extend motion TTL.
- Local movement lease remains at most 400 ms, charged from request start, checked by the priority-4 motor task every 5 ms independently of HTTP/I2C/reconnect. Same-sequence polling never renews motion. Browser heartbeats every 100 ms renew the backend's 300-ms command lease; successful HTTP/telemetry alone does not.
- Device bearer authentication now runs as a small async dependency instead of scheduling a thread-pool operation for each device request. Endpoint paths and authentication values do not change.
- Device responses include `X-Server-Duration-Ms`; firmware logs `handler_ms` and `rssi_dbm` with existing rate-limited diagnostics. Server slow/error warnings are limited to one per endpoint/outcome category per 5 s. The handler duration includes waiting for the request body through response creation; it is not CPU-only time and excludes delivery of the response back to ESP32. `handler_ms=-1` means no timing header was received. Compare both sides; do not infer network latency from access-log status alone. No credentials/payloads are logged.
- Status exposes `telemetry_fresh`. While online, IP, device uptime and robot state retain their last reported values; the dashboard explicitly labels aged state/uptime. They are not extrapolated or presented as fresh. IMU and motor readings still become null when stale; offline metadata clears. CSS is unchanged.
- A new browser hold is ignored until the previous STOP finishes. It then uses the new epoch; no automatic restart is added.

## MOVE/STOP trace

1. Holding a pointer/key creates a hold UUID and sends increasing `client_seq` heartbeats every 100 ms, with one command request in flight.
2. FastAPI checks epoch/hold/sequence and fresh device polling, then advances command sequence and sets a 300-ms deadline.
3. Firmware polls, validates the six-field JSON, server identity/epoch/sequence/TTL and subtracts the full round trip. Expired/duplicate-old commands cannot extend movement.
4. The existing motor task validates readiness, generation, expiry and the output-enable gate before calling MotorDriver. Outputs stay zero in the current disarmed configuration.
5. Release/cancel/blur prioritizes STOP over queued heartbeats. Backend STOP revokes the epoch; firmware's local deadline still stops motors if the STOP response is delayed/lost. Every HTTP failure also requests STOP and recovery before movement can resume.

## IMU: verified code, unresolved physical cause

No IMU/GPIO/I2C setting is changed: `Wire.begin(16,17)` precedes the boot scan and SparkFun initialization, clock is 100 kHz, bus transaction timeout 20 ms, retry 2 s, repeated error log interval 10 s. The driver checks 0x68 before 0x69 and requires a successful WHO_AM_I read equal to 0xEA. Six-axis fallback is attempted only after identity verification. Missing sensor data is unavailable/null, never synthetic.

An ACK at 0x69 with `Data Underflow` and printed 0x00 is not a valid identity read. Current logs cannot distinguish wiring, power, breakout-level compatibility, AD0 bias or a faulty bus/device. A 4-wire breakout may internally bias AD0; do not assume its address-select wiring from the external cable count. Bus initialization is retried if it fails; blindly resetting a working bus on every short read is not added without evidence. Git/dependency directories were not inspected as requested, so a historical working IMU implementation was not compared.

Physical checks for the next pass:

- With power removed, verify SDA16/SCL17/GND continuity, swapped/loose wires, breakout model and any AD0 strap/pull resistor.
- Identify the exact breakout specifications before changing VCC or pull-ups. Measure VCC at the module and idle SDA/SCL levels relative to the shared ground; compare to its stated limits. Do not assume the bare ICM-20948 and breakout accept the same logic voltage.
- If available, capture SDA/SCL during the WHO_AM_I transaction: address ACK, register/bank access, repeated start, returned byte count/value and rise times. Compare address stability and supply integrity when Wi-Fi transmits. Firmware cannot measure or prove these electrical conditions.

## Applying and checking

Restart FastAPI with the updated code before using the updated firmware (one worker, no reload). Hard-refresh the dashboard so its JavaScript understands `telemetry_fresh`. Run from the project root:

```bash
.venv/bin/uvicorn server.main:create_app --factory --host 0.0.0.0 --port 8000 --workers 1 --no-proxy-headers --env-file server/.env
```

Build and upload manually; close Serial Monitor before upload and verify the port if USB was reconnected:

```bash
~/.platformio/penv/bin/platformio run
~/.platformio/penv/bin/platformio run -t upload --upload-port /dev/ttyACM1
```

After upload, collect a finite 30-s boot/network trace. During transient HTTP errors expect the same device session with increasing telemetry sequence, immediate local STOP and a recovery STOP epoch; healthy polling must not repeatedly revoke the epoch. If HTTP -11 persists, compare RSSI, firmware request duration, backend `handler_ms`/access logs and a packet capture before changing timeout. No assurance of stable real motion is possible from host tests alone. Keep motor outputs disarmed until the existing electrical and wheel-direction checks have been completed.

## Validation

The bounded targeted suite covers device authentication/schema, command expiry, heartbeat renewal, polling non-renewal, recovery STOP with the same session, lost ACK/duplicate rejection, old-epoch rejection, stale metadata/measurements and the real C++ lease policy. Frontend mock tests cover repeated hold heartbeats, release/cancel, STOP priority, blocking new holds during STOP, epoch revocation and no auto-resume. Synthetic samples exist only in tests.

Results: 38 targeted backend/native-policy tests passed in 2.46 s. After adding the explicit old-MOVE-after-recovery/native watchdog regression, that native test was rerun alone and passed in 1.37 s. The frontend mock test passed. One upstream Starlette/AnyIO deprecation warning remains. Tests use bounded timeouts and no real device traffic.

Exactly one PlatformIO build succeeded in 32.10 s: RAM 48,600/327,680 bytes (14.8%), flash 1,135,544/3,342,336 bytes (34.0%). It compiled the final firmware changes; no upload was run. Physical watchdog timing, LAN latency improvement and IMU identity still need hardware verification.

Files changed:

- `include/communication/device_client.h`
- `src/communication/device_client.cpp`
- `src/communication/wifi_client.cpp`
- `server/api/routes.py`
- `server/main.py`
- `server/services/robot_service.py`
- `server/models/schemas.py`
- `server/static/app.js`
- `server/tests/test_device_liveness.py`
- `server/tests/test_frontend.cjs`
- `server/tests/firmware_policy.cpp`
- `docs/http_debug.md`
