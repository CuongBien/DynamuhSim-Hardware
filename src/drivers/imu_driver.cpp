#include "drivers/imu_driver.h"
#include <Wire.h>
#include <cmath>
#include <util/ICM_20948_REGISTERS.h>
#include "config/settings.h"

namespace Drivers {
namespace {
constexpr int expectedId = 0xEA;
constexpr int bmi088GyroId = 0x0F;
constexpr int bmi088AccId = 0x1E;

struct IdentityRead {
  int pointerCode;
  int received;
  int id;
};

// Use only before SparkFun takes ownership of the register bank.
IdentityRead readIdentity(uint8_t address) {
  Wire.beginTransmission(address);
  if (Wire.write(uint8_t(0x00)) != 1) {
    Wire.endTransmission(true);  // Release Wire's lock without queuing a repeated START.
    return {1, -1, -1};
  }
  // ESP32 defers the write and repeated START until requestFrom().
  const int pointer = Wire.endTransmission(false);
  if (pointer != 0) return {pointer, -1, -1};
  const int received = int(Wire.requestFrom(address, size_t(1), true));
  const int id = received == 1 && Wire.available() == 1 ? Wire.read() : -1;
  while (Wire.available()) Wire.read();
  return {pointer, received, id};
}

bool bmiWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  if (Wire.write(reg) != 1 || Wire.write(val) != 1) {
    Wire.endTransmission(true);
    return false;
  }
  return Wire.endTransmission(true) == 0;
}

int bmiReadBytes(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  if (Wire.write(reg) != 1) {
    Wire.endTransmission(true);
    return 1;
  }
  const int tx = Wire.endTransmission(false);
  if (tx != 0) return tx;
  const size_t got = Wire.requestFrom(addr, len, true);
  if (got != len) {
    while (Wire.available()) Wire.read();
    return -2;
  }
  for (size_t i = 0; i < len; ++i) {
    if (!Wire.available()) return -3;
    buf[i] = uint8_t(Wire.read());
  }
  return 0;
}

uint8_t probeBmi088Accel() {
  for (uint8_t addr : {uint8_t(0x18), uint8_t(0x19)}) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0) continue;
    const auto res = readIdentity(addr);
    if (res.pointerCode == 0 && res.id == bmi088AccId) return addr;
  }
  return 0;
}
}  // namespace

bool ImuDriver::beginBus() {
  ++startup.attempt;
  startup.probeCodes.fill(-1);
  startup.directIds.fill(-1);
  startup.bankCodes.fill(-1);
  startup.pointerCodes.fill(-1);
  startup.receivedBytes.fill(-1);
  startup.identities.fill(-1);
  startup.beginCode = startup.settleCode = -1;
  startup.sda = startup.scl = -1;
  if (wireNeedsEnd) {
    // Wire can still have an initialized HAL bus when end() fails.
    // Retry teardown before touching its pins or asking begin() to reopen it.
    if (!Wire.end()) return busFailure("I2C_END_FAIL");
    wireNeedsEnd = false;
  }
  // Release a wedged ICM-20948 holding SDA low after reset or I2C timeout.
  pinMode(Config::SDA_PIN, INPUT_PULLUP);
  pinMode(Config::SCL_PIN, INPUT_PULLUP);
  delayMicroseconds(10);
  startup.sda = digitalRead(Config::SDA_PIN);
  startup.scl = digitalRead(Config::SCL_PIN);
  if (startup.sda == LOW) {
    for (int pulse = 0; pulse < 9 && digitalRead(Config::SDA_PIN) == LOW; ++pulse) {
      pinMode(Config::SCL_PIN, OUTPUT);
      digitalWrite(Config::SCL_PIN, LOW);
      delayMicroseconds(5);
      pinMode(Config::SCL_PIN, INPUT_PULLUP);
      delayMicroseconds(5);
    }
    pinMode(Config::SDA_PIN, OUTPUT);
    digitalWrite(Config::SDA_PIN, LOW);
    delayMicroseconds(5);
    pinMode(Config::SCL_PIN, INPUT_PULLUP);
    delayMicroseconds(5);
    pinMode(Config::SDA_PIN, INPUT_PULLUP);
    delayMicroseconds(5);
  }
  // A failed begin can leave the HAL bus open after partial initialization.
  wireNeedsEnd = true;
  if (!Wire.begin(Config::SDA_PIN, Config::SCL_PIN, Config::I2C_HZ))
    return busFailure("I2C_BEGIN_FAIL");
  Wire.setTimeOut(Config::I2C_TIMEOUT_MS);
  return true;
}

bool ImuDriver::busFailure(const char *status) {
  readStatus = status;
  if (!startup.firstFailure) startup.firstFailure = readStatus;
  readError = true;
  readCode = int(ICM_20948_Stat_Err);
  if (!errorLogged || uint32_t(millis() - lastErrorLog) >= Config::IMU_ERROR_LOG_MS) {
    errorLogged = true;
    lastErrorLog = millis();
    Serial.printf("[IMU][ERROR] ESP32 I2C bus initialization: %s\n", status);
  }
  return false;
}
void ImuDriver::begin() {
  busReady = beginBus();
  if (!busReady) { lastProbe = millis(); return; }
  delay(100); // Sensor power-up settling; motor task is already running at STOP.
  probeImu();
}
Communication::ImuReading ImuDriver::snapshot() const {
  Communication::ImuReading sample;
  sample.connected = identityKnown;
  sample.initialized = imuInitialized;
  sample.readError = readError;
  sample.sampleSeq = sampleSeq;
  sample.readStatus = readStatus;
  sample.valid = imuInitialized && sampleValid && hasSample &&
                 uint32_t(millis() - lastSample) < Config::IMU_STALE_MS;
  sample.hasSample = hasSample;
  sample.magValid = magValid;
  sample.lastUpdate = lastSample;
  sample.lastMag = lastMag;
  sample.startup = startup;
  sample.lastReadFailureStage = lastReadFailureStage;
  sample.lastReadFailureCode = lastReadFailureCode;
  for (size_t i = 0; i < 9; ++i) sample.axes[i] = readings[i];
  return sample;
}
bool ImuDriver::configureFilter() {
  ICM_20948_dlpcfg_t dlpcfg = {};
  dlpcfg.a = acc_d23bw9_n34bw4;
  dlpcfg.g = gyr_d11bw6_n17bw8;
  return imu.setDLPFcfg(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr, dlpcfg) == ICM_20948_Stat_Ok &&
         imu.enableDLPF(ICM_20948_Internal_Acc, true) == ICM_20948_Stat_Ok &&
         imu.enableDLPF(ICM_20948_Internal_Gyr, true) == ICM_20948_Stat_Ok;
}
// SparkFun begin() also requires the AK09916. Keep real accel/gyro readings
// available if only that auxiliary sensor fails, using the same public API.
bool ImuDriver::startSixAxis() {
  // The standalone test recovered only intermittently after reset. Use its
  // bounded settle + checked six-axis setup, never a second reset here.
  if (imu.checkID() != ICM_20948_Stat_Ok) return false;
  if (imu.sleep(false) != ICM_20948_Stat_Ok ||
      imu.lowPower(false) != ICM_20948_Stat_Ok ||
      imu.i2cMasterEnable(false) != ICM_20948_Stat_Ok ||
      imu.setSampleMode(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr,
                        ICM_20948_Sample_Mode_Continuous) != ICM_20948_Stat_Ok) return false;
  ICM_20948_fss_t range = {};
  range.a = gpm2;
  range.g = dps250;
  return imu.setFullScale(ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr, range) == ICM_20948_Stat_Ok &&
         configureFilter();
}

bool ImuDriver::configureBmi088() {
  const auto gid = readIdentity(imuAddress);
  const auto aid = readIdentity(bmiAccAddress);
  if (gid.pointerCode != 0 || gid.id != bmi088GyroId) return false;
  if (aid.pointerCode != 0 || aid.id != bmi088AccId) return false;
  // Bosch BMI088 accel power-on sequence: active mode -> accel enable -> wait >= 50 ms.
  if (!bmiWriteReg(bmiAccAddress, 0x7C, 0x00)) return false;  // ACC_PWR_CONF: active
  delay(5);
  if (!bmiWriteReg(bmiAccAddress, 0x7D, 0x04)) return false;  // ACC_PWR_CTRL: accel on
  delay(50);
  if (!bmiWriteReg(bmiAccAddress, 0x40, 0x98)) return false;  // ACC_CONF: OSR2 @ 100 Hz (~23 Hz BW)
  if (!bmiWriteReg(bmiAccAddress, 0x41, 0x00)) return false;  // ACC_RANGE: +/-3g
  // Gyroscope: +/-500 deg/s, 100 Hz ODR / 32 Hz BW, normal mode.
  if (!bmiWriteReg(imuAddress, 0x0F, 0x02)) return false;     // GYRO_RANGE: +/-500 dps
  if (!bmiWriteReg(imuAddress, 0x10, 0x07)) return false;     // GYRO_BANDWIDTH: 100 Hz / 32 Hz
  if (!bmiWriteReg(imuAddress, 0x11, 0x00)) return false;     // GYRO_LPM1: normal
  uint8_t accPwr = 0, gyroRange = 0;
  if (bmiReadBytes(bmiAccAddress, 0x7D, &accPwr, 1) != 0 || accPwr != 0x04) return false;
  if (bmiReadBytes(imuAddress, 0x0F, &gyroRange, 1) != 0 || gyroRange != 0x02) return false;
  return true;
}

void ImuDriver::probeImu() {
  lastProbe = millis();
  const bool logErrors = !errorLogged || uint32_t(millis() - lastErrorLog) >= Config::IMU_ERROR_LOG_MS;
  if (logErrors) { errorLogged = true; lastErrorLog = millis(); }
  imuInitialized = sampleValid = magValid = magAvailable = false;
  settling = false;
  identityKnown = failurePending = isBmi088 = false;
  readStatus = "INITIALIZING";
  imuAddress = bmiAccAddress = 0;
  const char *probeFailure = "PROBE_NACK_ADDR";
  const char *identityFailure = nullptr;
  for (uint8_t address : {0x68, 0x69}) {
    const size_t index = address - 0x68;
    Wire.beginTransmission(address);
    const uint8_t busStatus = Wire.endTransmission();
    startup.probeCodes[index] = busStatus;
    if (busStatus != 0) {
      // An address failure must not mask a later stage reached at the other address.
      if (busStatus == 5) probeFailure = "PROBE_TIMEOUT";
      else if (busStatus == 4) probeFailure = "PROBE_BUS_ERR";
      else if (busStatus != 2) probeFailure = "PROBE_ERR";
      if (logErrors) Serial.printf("[IMU][WARN] I2C address=0x%02X probe_error=%u (SDA=%u SCL=%u)\n",
                    address, busStatus, Config::SDA_PIN, Config::SCL_PIN);
    } else if (logErrors) {
      Serial.printf("[IMU][INFO] I2C ACK at 0x%02X\n", address);
    }
  }
  // Wire maps both ESP_FAIL and ESP_ERR_NOT_FOUND to 2 for an empty probe.
  // Only on a double miss with idle lines, try a register transaction once
  // per address. Never configure a non-ACKing candidate on that evidence alone.
  const bool tryDirect = startup.probeCodes[0] == 2 && startup.probeCodes[1] == 2 &&
                         startup.sda == 1 && startup.scl == 1;
  for (uint8_t address : {0x68, 0x69}) {
    const size_t index = address - 0x68;
    if (startup.probeCodes[index] != 0) {
      if (!tryDirect) continue;
      const auto direct = readIdentity(address);
      startup.directIds[index] = direct.id < 0 ? -2 : direct.id;
      if (direct.id != expectedId && direct.id != bmi088GyroId) continue;
    }
    // Confirm a real WHO_AM_I / CHIP_ID before allowing library initialization/reset.
    Wire.beginTransmission(address);
    const bool queued = Wire.write(uint8_t(0x7F)) == 1 && Wire.write(uint8_t(0)) == 1;
    const auto bankStatus = Wire.endTransmission(true);
    startup.bankCodes[index] = queued ? bankStatus : 1;
    IdentityRead result{-1, -1, -1};
    if (startup.bankCodes[index] != 0) {
      // BMI088 gyro may NACK writes to ICM-20948's bank register 0x7F (code 3).
      if (startup.bankCodes[index] == 3) {
        result = readIdentity(address);
        if (result.pointerCode != 0 || result.id != bmi088GyroId) {
          identityFailure = "BANK0_TX_ERR";
          continue;
        }
      } else {
        identityFailure = "BANK0_TX_ERR";
        continue;
      }
    } else {
      result = readIdentity(address);
    }
    startup.pointerCodes[index] = result.pointerCode;
    startup.receivedBytes[index] = result.received;
    if (result.pointerCode != 0) { identityFailure = "WHOAMI_TX_ERR"; continue; }
    if (result.id < 0) { identityFailure = "WHOAMI_RX_ERR"; continue; }
    startup.identities[index] = result.id;
    if (result.id == bmi088GyroId) {
      const uint8_t accAddr = probeBmi088Accel();
      if (accAddr == 0) {
        identityFailure = "BMI088_NO_ACC";
        if (logErrors) Serial.printf("[IMU][WARN] BMI088 gyro at 0x%02X but accel 0x18/0x19 missing\n", address);
        continue;
      }
      isBmi088 = true;
      imuAddress = address;
      bmiAccAddress = accAddr;
      identityKnown = true;
      bmiWriteReg(imuAddress, 0x14, 0xB6);     // GYRO_SOFTRESET
      bmiWriteReg(bmiAccAddress, 0x7E, 0xB6);  // ACC_SOFTRESET
      readCode = 0;
      startup.beginCode = 0;
      if (logErrors) Serial.printf("[IMU][INFO] BMI088 detected gyro=0x%02X accel=0x%02X; settling 60 ms\n",
                                  imuAddress, bmiAccAddress);
      settling = true;
      settledFrom = millis();
      return;
    }
    if (result.id != expectedId) {
      identityFailure = "WHOAMI_BAD_ID";
      if (logErrors) Serial.printf("[IMU][WARN] addr=0x%02X invalid WHO_AM_I=%d\n", address, result.id);
      continue;
    }
    imuAddress = address;
    identityKnown = true;
    startupStatus = imu.begin(Wire, address == 0x69); // AD0 bit, not full address.
    readCode = int(startupStatus);
    startup.beginCode = readCode;
    if (logErrors) Serial.printf("[IMU][INFO] addr=0x%02X verified WHO_AM_I=0xEA begin_status=%d; settling 250 ms\n",
                                address, int(startupStatus));
    settling = true;
    settledFrom = millis();
    return;
  }
  busReady = false;
  readStatus = identityFailure ? identityFailure : probeFailure;
  if (!startup.firstFailure) startup.firstFailure = readStatus;
  readError = true;
  readCode = int(ICM_20948_Stat_Err); // No valid identity; not a measured Wire error.
  if (logErrors) Serial.println("[IMU][ERROR] IMU (BMI088/ICM-20948) unavailable; retry every 2 s, error log every 10 s");
}

void ImuDriver::updateBmi088(uint32_t now) {
  if (hasSample && uint32_t(now - lastSample) < 10U) return;  // 100 Hz ODR ceiling
  uint8_t abuf[6] = {}, gbuf[6] = {};
  const int aCode = bmiReadBytes(bmiAccAddress, 0x12, abuf, sizeof(abuf));
  if (aCode != 0) { readFailure("bmi_acc", aCode); return; }
  const int gCode = bmiReadBytes(imuAddress, 0x02, gbuf, sizeof(gbuf));
  if (gCode != 0) { readFailure("bmi_gyr", gCode); return; }
  auto le16 = [](const uint8_t *p) -> int16_t {
    return static_cast<int16_t>(uint16_t(p[0]) | (uint16_t(p[1]) << 8));
  };
  constexpr float BMI_ACC_3G_TO_MS2 = 3.0f * 9.80665f / 32768.0f;
  constexpr float BMI_GYR_500_TO_DPS = 500.0f / 32768.0f;
  const std::array<float, 6> next = {
      le16(abuf + 0) * BMI_ACC_3G_TO_MS2,
      le16(abuf + 2) * BMI_ACC_3G_TO_MS2,
      le16(abuf + 4) * BMI_ACC_3G_TO_MS2,
      le16(gbuf + 0) * BMI_GYR_500_TO_DPS,
      le16(gbuf + 2) * BMI_GYR_500_TO_DPS,
      le16(gbuf + 4) * BMI_GYR_500_TO_DPS,
  };
  for (float axis : next) {
    if (!std::isfinite(axis)) {
      readFailure("axes", -1);
      readStatus = "INVALID_SAMPLE";
      return;
    }
  }
  const float accNormSq = next[0] * next[0] + next[1] * next[1] + next[2] * next[2];
  if (accNormSq < 0.25f) {
    readFailure("bmi_acc_zero", -4);
    return;
  }
  for (size_t i = 0; i < next.size(); ++i) readings[i] = next[i];
  lastSample = now;
  if (!hasSample) startup.firstSampleMs = lastSample;
  ++sampleSeq;
  readStatus = "OK";
  readCode = 0;
  failurePending = readError = false;
  sampleValid = hasSample = true;
}

void ImuDriver::update() {
  const uint32_t now = millis();
  if (updates && uint32_t(now-previousUpdate) > maxUpdateGap) maxUpdateGap = now-previousUpdate;
  previousUpdate = now;
  ++updates;
  logDiagnostics(); // Previous read result; bounded to once per 2 s, loop owns Serial.
  if (settling) {
    if (isBmi088) {
      if (uint32_t(millis() - settledFrom) < 60U) return;
      settling = false;
      imuInitialized = configureBmi088();
      identityKnown = imuInitialized;
      magAvailable = false;
      readStatus = imuInitialized ? "WAITING_SAMPLE" : "SETTLE_CFG_FAIL";
      readCode = imuInitialized ? 0 : -1;
      startup.settleCode = readCode;
      readError = !imuInitialized;
      lastProbe = millis();
      if (imuInitialized) {
        initializedAt = millis();
        Serial.printf("[IMU][INFO] BMI088 ready gyro=0x%02X accel=0x%02X (±3g, ±500dps, 100Hz)\n",
                      imuAddress, bmiAccAddress);
      } else {
        if (!startup.firstFailure) startup.firstFailure = readStatus;
        busReady = false;
      }
      return;
    }
    if (uint32_t(millis() - settledFrom) < 250) return;
    settling = false;
    const uint8_t identity = imu.getWhoAmI();
    const auto identityStatus = imu.status;
    const bool identified = identityStatus == ICM_20948_Stat_Ok && identity == expectedId;
    identityKnown = identified;
    magAvailable = identified && startupStatus == ICM_20948_Stat_Ok;
    imuInitialized = identified && (magAvailable || startSixAxis()) && configureFilter();
    readStatus = imuInitialized ? "WAITING_SAMPLE" : (identified ? "SETTLE_CFG_FAIL" : "SETTLE_NO_ID");
    readCode = int(imu.status);
    startup.settleCode = readCode;
    readError = !imuInitialized;
    lastProbe = millis();
    if (imuInitialized) {
      initializedAt = millis(); // Initialization is not a new sample timestamp.
      Serial.printf("[IMU][INFO] addr=0x%02X begin_status=%d six_axis_configured=true magnetometer=%s; waiting for fresh sample\n",
                    imuAddress, int(startupStatus), magAvailable ? "available" : "unavailable");
    } else {
      if (!startup.firstFailure) startup.firstFailure = readStatus;
      busReady = false;
      if (!errorLogged || uint32_t(millis() - lastErrorLog) >= Config::IMU_ERROR_LOG_MS) {
        errorLogged = true; lastErrorLog = millis();
        Serial.printf("[IMU][WARN] addr=0x%02X unavailable after settle; ID_status=%d config_status=%d; manual web control unaffected\n",
                      imuAddress, int(identityStatus), int(imu.status));
      }
    }
    return;
  }
  if (!imuInitialized) {
    if (uint32_t(millis() - lastProbe) >= Config::IMU_RETRY_MS) {
      if (!busReady) busReady = beginBus();
      if (busReady) probeImu();
      else lastProbe = millis();
    }
    return;
  }
  if (isBmi088) {
    updateBmi088(now);
    return;
  }
  // SparkFun NoData means either DRDY=0 or a short I2C transaction. Read the
  // same register through its bound callback; setBank keeps the cache coherent.
  const auto bankStatus = imu.setBank(0);
  if (bankStatus != ICM_20948_Stat_Ok) { readFailure("bank", bankStatus); return; }
  uint8_t ready = 0;
  const auto readyStatus = imu._serif.read(AGB0_REG_INT_STATUS_1, &ready, 1, imu._serif.user);
  if (readyStatus != ICM_20948_Stat_Ok) { readFailure("ready", readyStatus); return; }
  if (!(ready & 1)) {
    readStatus = "NO_NEW_DATA"; readCode = 0;
    failurePending = readError = false;
    const uint32_t since = sampleValid && hasSample ? lastSample : initializedAt;
    if (uint32_t(millis()-since) >= Config::IMU_NO_SAMPLE_RECOVERY_MS)
      recover("NO_SAMPLE_TIMEOUT");
    return; // Keep last good axes, timestamp and counter. Snapshot applies stale.
  }
  imu.getAGMT();
  if (imu.status != ICM_20948_Stat_Ok) { readFailure("agmt", imu.status); return; }
  constexpr float MG_TO_MS2 = 9.80665f / 1000.0f;
  const std::array<float, 6> next = {imu.accX() * MG_TO_MS2, imu.accY() * MG_TO_MS2,
                                   imu.accZ() * MG_TO_MS2, imu.gyrX(), imu.gyrY(), imu.gyrZ()};
  for (float axis : next) {
    if (!std::isfinite(axis)) {
      readFailure("axes", -1);
      readStatus = "INVALID_SAMPLE";
      return;
    }
  }
  for (size_t i = 0; i < next.size(); ++i) readings[i] = next[i];
  lastSample = millis();
  if (!hasSample) startup.firstSampleMs = lastSample;
  ++sampleSeq;
  readStatus = "OK"; readCode = 0;
  failurePending = readError = false;
  sampleValid = hasSample = true;
  // AK09916 ST1.DRDY and ST2.HOFL: do not publish zeros or overflow as data.
  if (!magAvailable || (imu.agmt.magStat2 & 0x08)) magValid = false;
  else if (imu.agmt.magStat1 & 0x01) {
    const float mx = imu.magX(), my = imu.magY(), mz = imu.magZ();
    magValid = std::isfinite(mx) && std::isfinite(my) && std::isfinite(mz);
    if (magValid) {
      readings[6] = mx; readings[7] = my; readings[8] = mz;
      lastMag = millis();
    }
  }
}

void ImuDriver::readFailure(const char *stage, int code) {
  lastReadFailureStage = stage;
  lastReadFailureCode = code;
  readStatus = "I2C_ERROR"; readCode = code; readError = true;
  if (!failurePending) { firstFailure = millis(); failurePending = true; }
  if (uint32_t(millis()-firstFailure) >= 600U) recover("BUS_ERROR_TIMEOUT");
}
void ImuDriver::recover(const char *reason) {
  busReady = false;
  imuInitialized = false;
  settling = false;
  failurePending = false;
  if (readError) identityKnown = false;
  readStatus = reason;
  // Trigger immediate I2C bus clear + probe on next update(); subsequent failures wait IMU_RETRY_MS.
  lastProbe = millis() - Config::IMU_RETRY_MS;
}
void ImuDriver::logDiagnostics() {
  const uint32_t now = millis();
  if (diagnosticLogged && uint32_t(now-lastDiagnostic) < 2000) return;
  diagnosticLogged = true; lastDiagnostic = now;
  const auto sample = snapshot();
  const char *reason = sample.valid ? (readError ? "LAST_GOOD_SAMPLE" : "OK") :
                      !imuInitialized ? readStatus : !hasSample ? "NO_SAMPLE" : "STALE";
  Serial.printf("[IMU][READ] initialized=%s connected=%s status=%s code=%d sample_seq=%lu age_ms=%ld valid=%s reason=%s updates=%lu max_update_gap_ms=%lu\n",
                imuInitialized ? "true" : "false", identityKnown ? "true" : "false",
                readStatus, readCode, static_cast<unsigned long>(sampleSeq),
                hasSample ? static_cast<long>(now-lastSample) : -1L,
                sample.valid ? "true" : "false", reason, static_cast<unsigned long>(updates),
                static_cast<unsigned long>(maxUpdateGap));
  maxUpdateGap = 0;
}

}
