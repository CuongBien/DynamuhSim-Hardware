#include <Arduino.h>
#include <Wire.h>
#include <ICM_20948.h>
#include <cmath>
#include "config/settings.h"

namespace {
constexpr uint32_t I2C_HZ = 100000, RETRY_MS = 5000, READ_MS = 20;
constexpr uint16_t I2C_TIMEOUT_MS = 20;
// Controlled reset-recovery experiment: SparkFun already waits 50 ms inside
// begin(). Wait a further bounded interval without issuing any I2C traffic.
constexpr uint32_t POWER_SETTLE_MS = 100, RESET_SETTLE_MS = 250;
constexpr uint32_t PRINT_MS = 200, SAMPLE_TIMEOUT_MS = 1000;
constexpr float MG_TO_MS2 = 9.80665f / 1000.0f;
// ICM-20948 datasheet: REG_BANK_SEL=0x7F (all banks), bank 0 WHO_AM_I=0x00.
constexpr uint8_t REG_BANK_SEL = 0x7F, WHO_AM_I = 0x00, EXPECTED_ID = 0xEA;
enum class State { BUS_FAILED, PROBE_WAIT, RESET_WAIT, READING };
State state = State::BUS_FAILED;
// Test-local transport: do not patch the cached dependency or main firmware.
class DiagnosticIMU : public ICM_20948_I2C {
 public:
  void invalidateBankCache() { _device._last_bank = 255; }
};
DiagnosticIMU imu;
unsigned traceSuccesses = 0, traceErrors = 0, transportErrors = 0;
int transportBank = -1;
void trace(bool ok, const char *op, uint8_t addr, uint8_t reg, uint32_t len,
           size_t queued, int tx, size_t reported, int available, size_t read) {
  if (!ok) ++transportErrors;
  unsigned &budget = ok ? traceSuccesses : traceErrors;
  if (budget++ >= 8) return; // At most eight successes and eight failures per attempt.
  Serial.printf("[LIB-I2C] op=%s addr=0x%02X bank=%d reg=0x%02X requested_len=%lu queued=%u end_tx=%d requestFrom=%u available=%d bytes_read=%u result=%s mode=%s\n",
                op, addr, transportBank, reg, static_cast<unsigned long>(len),
                unsigned(queued), tx, unsigned(reported), available, unsigned(read), ok ? "OK" : "FAILED",
                op[0] == 'R' ? "REPEATED_START" : "STOP");
}
ICM_20948_Status_e tracedWrite(uint8_t reg, uint8_t *data, uint32_t len, void *user) {
  auto *device = static_cast<ICM_20948_I2C *>(user);
  if (!device || !device->_i2c) return ICM_20948_Stat_ParamErr;
  auto &bus = *device->_i2c;
  bus.beginTransmission(device->_addr);
  size_t queued = bus.write(reg);
  queued += bus.write(data, size_t(len));
  const int tx = bus.endTransmission(true);
  const bool ok = tx == 0 && queued == size_t(len) + 1;
  if (ok && reg == REG_BANK_SEL && len == 1) transportBank = (data[0] >> 4) & 3;
  trace(ok, "WRITE_STOP", device->_addr, reg, len, queued, tx, 0, 0, 0);
  return ok ? ICM_20948_Stat_Ok : ICM_20948_Stat_Err;
}
ICM_20948_Status_e tracedRead(uint8_t reg, uint8_t *data, uint32_t len, void *user) {
  auto *device = static_cast<ICM_20948_I2C *>(user);
  if (!device || !device->_i2c) return ICM_20948_Stat_ParamErr;
  auto &bus = *device->_i2c;
  bus.beginTransmission(device->_addr);
  const size_t queued = bus.write(reg);
  const int tx = bus.endTransmission(false);
  // ESP32 Wire defers the combined write/read until requestFrom. end_tx=0
  // alone does NOT prove that the register pointer was acknowledged.
  const size_t reported = bus.requestFrom(device->_addr, size_t(len), true);
  const int available = bus.available();
  size_t bytesRead = 0;
  while (bus.available()) {
    const int value = bus.read();
    if (value < 0) break;
    if (bytesRead < len) data[bytesRead] = uint8_t(value);
    ++bytesRead;
  }
  const bool ok = tx == 0 && queued == 1 && reported == len && bytesRead == len;
  trace(ok, "READ", device->_addr, reg, len, queued, tx, reported, available, bytesRead);
  return ok ? ICM_20948_Stat_Ok : ICM_20948_Stat_NoData;
}
uint8_t address = 0;
uint32_t stateSince = 0, probeDelay = POWER_SETTLE_MS;
uint32_t lastRead = 0, lastGoodSample = 0, lastPrint = 0;
ICM_20948_Status_e beginStatus = ICM_20948_Stat_Err;

struct Identity {
  int ackTx = -1, bankTx = -1, registerTx = -1, value = -1;
  size_t bankQueued = 0, registerQueued = 0, reported = 0, bytesRead = 0;
  bool valid() const {
    return ackTx == 0 && bankTx == 0 && bankQueued == 2 &&
           registerTx == 0 && registerQueued == 1 && reported == 1 &&
           bytesRead == 1 && value == EXPECTED_ID;
  }
};
Identity probe(uint8_t target, bool pointerStop = false) {
  Identity result;
  Wire.beginTransmission(target);
  result.ackTx = Wire.endTransmission();
  if (result.ackTx == 0) {
    Wire.beginTransmission(target);
    result.bankQueued = Wire.write(REG_BANK_SEL);
    result.bankQueued += Wire.write(uint8_t(0)); // Select bank 0 explicitly.
    result.bankTx = Wire.endTransmission();
    if (result.bankTx == 0 && result.bankQueued == 2) {
      Wire.beginTransmission(target);
      result.registerQueued = Wire.write(WHO_AM_I);
      result.registerTx = Wire.endTransmission(pointerStop);
      if (result.registerTx == 0 && result.registerQueued == 1) {
        result.reported = Wire.requestFrom(target, size_t(1), true);
        while (Wire.available()) {
          const int byte = Wire.read();
          if (byte < 0) break;
          if (result.bytesRead == 0) result.value = byte;
          ++result.bytesRead;
        }
      }
    }
  }
  Serial.printf("[PROBE] addr=0x%02X ACK=%s ack_tx=%d bank_tx=%d bank_queued=%u reg_tx=%d reg_queued=%u requested=1 reported=%u bytes_read=%u WHO_AM_I=",
                target, result.ackTx == 0 ? "YES" : "NO", result.ackTx, result.bankTx,
                unsigned(result.bankQueued), result.registerTx, unsigned(result.registerQueued),
                unsigned(result.reported), unsigned(result.bytesRead));
  if (result.value < 0) Serial.print("UNAVAILABLE");
  else Serial.printf("0x%02X", result.value);
  Serial.printf(" valid=%s mode=%s (expected 0xEA; tx=-1 means not attempted)\n",
                result.valid() ? "true" : "false", pointerStop ? "STOP" : "REPEATED_START");
  return result;
}
void retry(const char *reason) {
  state = State::PROBE_WAIT;
  stateSince = millis();
  probeDelay = RETRY_MS;
  Serial.printf("[IMU][ERROR] sample=UNAVAILABLE reason=%s; retry in %lu ms; no stale axes published\n",
                reason, static_cast<unsigned long>(RETRY_MS));
}
bool checked(const char *operation, ICM_20948_Status_e result) {
  // Some library C helpers overwrite intermediate return codes. A failed
  // transport anywhere in this session must also invalidate the operation.
  if (result == ICM_20948_Stat_Ok && transportErrors == 0) return true;
  Serial.printf("[IMU][ERROR] op=%s status=%d detail=%s transport_errors=%u\n",
                operation, int(result), imu.statusString(result), transportErrors);
  retry(operation);
  return false;
}
bool verifyLibraryIdentity() {
  if (!checked("setBank(0)", imu.setBank(0))) return false;
  const uint8_t identity = imu.getWhoAmI();
  if (!checked("getWhoAmI", imu.status)) return false; // Do not print an initialized 0 as data.
  Serial.printf("[IMU] library WHO_AM_I=0x%02X read_status=OK valid=%s\n", identity,
                identity == EXPECTED_ID ? "true" : "false");
  if (identity == EXPECTED_ID) return true;
  retry("WHO_AM_I mismatch");
  return false;
}
void discover() {
  // Raw bank access is used ONLY before begin(), which resets SparkFun's bank
  // cache. Once bound, use library bank APIs to keep that cache consistent.
  const auto at68 = probe(0x68);
  const auto at69 = probe(0x69);
  // Controlled comparison, before library ownership. Never interleave raw bank
  // changes with a running library session. Do not automatically switch modes.
  if (at68.ackTx == 0) probe(0x68, true);
  if (at69.ackTx == 0) probe(0x69, true);
  if (!at68.valid() && !at69.valid()) { retry("neither address has a valid identity read"); return; }
  address = at68.valid() ? 0x68 : 0x69;
  const bool ad0 = address == 0x69; // API expects a bit, NOT address 0x68/0x69.
  static bool firstAttempt = true;
  const bool debugThisAttempt = firstAttempt;
  firstAttempt = false; // Library debug only on the first begin attempt.
  if (debugThisAttempt) imu.enableDebugging(Serial);
  const auto startup = imu.begin(Wire, ad0); // Third AD0 GPIO stays unused (four-wire module).
  beginStatus = startup;
  imu.disableDebugging();
  Serial.printf("[IMU] SparkFun begin addr=0x%02X AD0=%u status=%d detail=%s\n",
                address, unsigned(ad0), int(startup), imu.statusString(startup));
  Serial.printf("[BINDING] actual_addr=0x%02X wire_matches=%s\n", imu._addr, imu._i2c == &Wire ? "true" : "false");
  if (imu._i2c != &Wire || imu._addr != address) { retry("library binding mismatch"); return; }
  // No immediate getWhoAmI/setBank after a failed reset sequence. Also do not
  // rerun startupDefault: that would reset again and reproduce the same timing.
  state = State::RESET_WAIT;
  stateSince = millis();
  Serial.printf("[SETTLE] begin_status=%d quiet_wait_ms=%lu; no additional reset; sample=UNAVAILABLE\n",
                int(startup), static_cast<unsigned long>(RESET_SETTLE_MS));
}
void configureAccelGyro() {
  Serial.printf("[SETTLE] elapsed_ms=%lu; checking native ID before traced transport\n",
                static_cast<unsigned long>(millis() - stateSince));
  const uint8_t nativeId = imu.getWhoAmI();
  const auto nativeStatus = imu.status; // Capture THIS transaction, not begin's status.
  Serial.printf("[NATIVE] actual_addr=0x%02X wire_matches=%s getWhoAmI_status=%d WHO_AM_I=",
                imu._addr, imu._i2c == &Wire ? "true" : "false", int(nativeStatus));
  if (nativeStatus == ICM_20948_Stat_Ok) Serial.printf("0x%02X\n", nativeId);
  else Serial.println("UNAVAILABLE");
  traceSuccesses = traceErrors = transportErrors = 0;
  transportBank = -1;
  imu._serif.read = tracedRead;
  imu._serif.write = tracedWrite;
  imu.invalidateBankCache(); // Force a real bank-select through the traced callback.
  if (!verifyLibraryIdentity()) return;
  uint8_t power = 0;
  const auto powerStatus = imu._serif.read(0x06, &power, 1, imu._serif.user); // Bank 0, PWR_MGMT_1.
  if (!checked("read PWR_MGMT_1 after settle", powerStatus)) return;
  Serial.printf("[POWER] PWR_MGMT_1=0x%02X reset=%u sleep=%u begin_status=%d\n",
                power, unsigned((power >> 7) & 1), unsigned((power >> 6) & 1), int(beginStatus));
  if (power & 0x80) { retry("DEVICE_RESET still asserted after settle"); return; }
  if (beginStatus != ICM_20948_Stat_Ok)
    Serial.println("[RECOVERY] begin remains FAILED; independently validating accel/gyro configuration; magnetometer not initialized; sample=UNAVAILABLE until a fresh burst succeeds");
  constexpr uint8_t sensors = ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr;
  ICM_20948_fss_t range = {};
  range.a = gpm2; range.g = dps250;
  if (!checked("sleep(false)", imu.sleep(false)) ||
      !checked("lowPower(false)", imu.lowPower(false)) ||
      !checked("i2cMasterEnable(false)", imu.i2cMasterEnable(false)) ||
      !checked("continuous accel/gyro", imu.setSampleMode(sensors, ICM_20948_Sample_Mode_Continuous)) ||
      !checked("setFullScale", imu.setFullScale(sensors, range)) ||
      !checked("accel DLPF bypass", imu.enableDLPF(ICM_20948_Internal_Acc, false)) ||
      !checked("gyro DLPF bypass", imu.enableDLPF(ICM_20948_Internal_Gyr, false))) return;
  // Manual six-axis initialization must also explicitly enable all axes.
  if (!checked("setBank(0) enable axes", imu.setBank(0))) return;
  uint8_t axesPower = 0; // PWR_MGMT_2: all accel/gyro disable bits cleared.
  if (!checked("enable accel/gyro axes", imu._serif.write(0x07, &axesPower, 1, imu._serif.user))) return;
  uint8_t powerReadback = 0, axesReadback = 0;
  if (!checked("read back PWR_MGMT_1", imu._serif.read(0x06, &powerReadback, 1, imu._serif.user)) ||
      !checked("read back PWR_MGMT_2", imu._serif.read(0x07, &axesReadback, 1, imu._serif.user))) return;
  Serial.printf("[POWER] configured PWR_MGMT_1=0x%02X PWR_MGMT_2=0x%02X\n", powerReadback, axesReadback);
  if ((powerReadback & 0xE0) || (axesReadback & 0x3F)) { retry("power configuration readback mismatch"); return; }
  state = State::READING;
  lastGoodSample = lastRead = millis();
  Serial.printf("[IMU][CONFIGURED] addr=0x%02X begin_status=%d mode=checked_accel_gyro; awaiting fresh burst; magnetometer not required or reported\n",
                address, int(beginStatus));
}
void readFreshSample() {
  const bool ready = imu.dataReady();
  const auto readyStatus = imu.status;
  if (transportErrors) { checked("dataReady transport", readyStatus); return; }
  if (!ready || readyStatus != ICM_20948_Stat_Ok) {
    if (readyStatus != ICM_20948_Stat_Ok && readyStatus != ICM_20948_Stat_NoData)
      checked("dataReady", readyStatus);
    else if (uint32_t(millis() - lastGoodSample) >= SAMPLE_TIMEOUT_MS)
      retry("no new accel/gyro sample for 1000 ms");
    return;
  }
  imu.getAGMT();
  if (!checked("getAGMT", imu.status)) return;
  // SparkFun 1.3.2 accX/Y/Z return mg, gyrX/Y/Z return degrees/second.
  const float ax = imu.accX() * MG_TO_MS2, ay = imu.accY() * MG_TO_MS2, az = imu.accZ() * MG_TO_MS2;
  const float gx = imu.gyrX(), gy = imu.gyrY(), gz = imu.gyrZ();
  const float magnitude = std::sqrt(ax * ax + ay * ay + az * az);
  if (!std::isfinite(magnitude) || !std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz)) {
    retry("non-finite sample"); return;
  }
  lastGoodSample = millis();
  if (uint32_t(lastGoodSample - lastPrint) < PRINT_MS) return;
  lastPrint = lastGoodSample;
  Serial.printf("[ACCEL] ms=%lu Ax=%.3f Ay=%.3f Az=%.3f norm=%.3f m/s^2 Gx=%.3f Gy=%.3f Gz=%.3f deg/s status=OK fresh=true\n",
                static_cast<unsigned long>(lastGoodSample), ax, ay, az, magnitude, gx, gy, gz);
}
}

void setup() {
  // No motor driver/LEDC setup: drive EN low first, then both direction pins low.
  for (const auto &pins : Config::MOTOR_PINS) { pinMode(pins.pwm, OUTPUT); digitalWrite(pins.pwm, LOW); }
  for (const auto &pins : Config::MOTOR_PINS) {
    pinMode(pins.in1, OUTPUT); digitalWrite(pins.in1, LOW);
    pinMode(pins.in2, OUTPUT); digitalWrite(pins.in2, LOW);
  }
  Serial.begin(Config::SERIAL_BAUD);
  Serial.println("[BOOT] IMU-only test; all motor EN/IN outputs LOW; no PWM/network/encoder");
  const bool busReady = Wire.begin(Config::SDA_PIN, Config::SCL_PIN); // Once per boot.
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  Serial.printf("[I2C] begin=%s SDA=%u SCL=%u clock_hz=%lu timeout_ms=%u\n", busReady ? "OK" : "FAILED",
                Config::SDA_PIN, Config::SCL_PIN, static_cast<unsigned long>(I2C_HZ), I2C_TIMEOUT_MS);
  stateSince = millis();
  if (busReady) state = State::PROBE_WAIT;
  else Serial.println("[I2C][ERROR] Wire initialization failed; no reads attempted; check bus/config then reset");
}
void loop() {
  const uint32_t now = millis();
  if (state == State::PROBE_WAIT && uint32_t(now - stateSince) >= probeDelay) discover();
  else if (state == State::RESET_WAIT && uint32_t(now - stateSince) >= RESET_SETTLE_MS) configureAccelGyro();
  else if (state == State::READING && uint32_t(now - lastRead) >= READ_MS) {
    lastRead = now;
    readFreshSample();
  }
  delay(1); // Yield; never disable system watchdogs.
}
