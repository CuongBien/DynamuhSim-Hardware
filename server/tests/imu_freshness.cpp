#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include "drivers/imu_driver.h"
#include "config/settings.h"
TestSerial Serial;
TwoWire Wire;
static uint32_t clockMs=0;
uint32_t millis() { return clockMs; }
void delay(uint32_t ms) { clockMs+=ms; }
void retryAfterFailedWireEnd() {
  Drivers::ImuDriver driver;
  Wire.probeCodes = {2, 2};
  driver.begin();
  assert(Wire.beginCalls == 1);

  Wire.canEnd = false;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  auto sample = driver.snapshot();
  assert(!std::strcmp(sample.readStatus, "I2C_END_FAIL"));
  assert(sample.readError && !sample.valid && sample.sampleSeq == 0);
  assert(Wire.endCalls == 1 && Wire.beginCalls == 1);
  assert(sample.startup.probeCodes[0] == -1 && sample.startup.probeCodes[1] == -1);

  clockMs += Config::IMU_RETRY_MS - 1;
  driver.update();
  assert(Wire.endCalls == 1 && Wire.beginCalls == 1);
  ++clockMs;
  Wire.canEnd = true;
  Wire.probeCodes = {2, 0};
  driver.update();
  assert(Wire.endCalls == 2 && Wire.beginCalls == 2);
  clockMs += 250;
  driver.update();
  assert(driver.snapshot().initialized && !driver.snapshot().valid);
  driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq == 1);

  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
void retryAfterPartialWireBegin() {
  Drivers::ImuDriver driver;
  Wire.partialBeginFailure = true;
  driver.begin();
  assert(!std::strcmp(driver.snapshot().readStatus, "I2C_BEGIN_FAIL"));
  assert(Wire.beginCalls == 1 && !driver.snapshot().valid);

  Wire.canEnd = false;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "I2C_END_FAIL"));
  assert(Wire.endCalls == 1 && Wire.beginCalls == 1);

  Wire.canEnd = true;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(Wire.endCalls == 2 && Wire.beginCalls == 2);
  clockMs += 250;
  driver.update();
  driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq == 1);

  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
void startupStages() {
  Drivers::ImuDriver driver;
  Wire.probeCodes = {2, 2};
  driver.begin();
  const auto initialProbe = driver.snapshot();
  assert(!std::strcmp(initialProbe.readStatus, "PROBE_NACK_ADDR"));
  assert(initialProbe.startup.attempt == 1);
  assert(initialProbe.startup.sda == 1 && initialProbe.startup.scl == 1);
  assert(initialProbe.startup.probeCodes[0] == 2 && initialProbe.startup.probeCodes[1] == 2);
  assert(initialProbe.startup.directIds[0] == -2 && initialProbe.startup.directIds[1] == -2);
  assert(Wire.directReads[0] == 1 && Wire.directReads[1] == 1);
  assert(initialProbe.startup.identities[0] == -1 && initialProbe.startup.identities[1] == -1);
  assert(initialProbe.startup.bankCodes[0] == -1 && initialProbe.startup.bankCodes[1] == -1);
  assert(!driver.snapshot().valid && driver.snapshot().sampleSeq == 0);

  Wire.canBegin = false;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "I2C_BEGIN_FAIL"));
  assert(driver.snapshot().readError && driver.snapshot().sampleSeq == 0);
  assert(driver.snapshot().startup.attempt == 2);
  assert(driver.snapshot().startup.probeCodes[0] == -1 && driver.snapshot().startup.probeCodes[1] == -1);
  assert(driver.snapshot().startup.directIds[0] == -1 && driver.snapshot().startup.directIds[1] == -1);
  assert(!std::strcmp(driver.snapshot().startup.firstFailure, "PROBE_NACK_ADDR"));

  Wire.canBegin = true;
  Wire.probeCodes = {0, 5};
  Wire.bankCodes[0] = 4;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "BANK0_TX_ERR"));
  assert(driver.snapshot().startup.bankCodes[0] == 4);
  assert(driver.snapshot().startup.pointerCodes[0] == -1);

  Wire.bankCodes[0] = 0;
  Wire.pointerCodes[0] = 5;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "WHOAMI_TX_ERR"));
  assert(driver.snapshot().startup.pointerCodes[0] == 5);
  assert(driver.snapshot().startup.receivedBytes[0] == -1);

  Wire.pointerCodes[0] = 0;
  Wire.identities[0] = -1;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "WHOAMI_RX_ERR"));
  assert(driver.snapshot().startup.receivedBytes[0] == 0);

  Wire.identities[0] = 0xEA;
  Wire.identityByteAvailable = false;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "WHOAMI_RX_ERR"));
  assert(driver.snapshot().startup.receivedBytes[0] == 1);
  assert(driver.snapshot().startup.identities[0] == -1);

  Wire.identityByteAvailable = true;
  Wire.identities[0] = 0x10;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "WHOAMI_BAD_ID"));
  assert(driver.snapshot().startup.probeCodes[0] == 0 && driver.snapshot().startup.probeCodes[1] == 5);
  assert(driver.snapshot().startup.identities[0] == 0x10 && driver.snapshot().startup.identities[1] == -1);

  Wire.probeCodes = {2, 0};
  ICM_20948_I2C::filterStatus = ICM_20948_Stat_NoData;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  clockMs += 250;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "SETTLE_CFG_FAIL"));
  assert(driver.snapshot().startup.beginCode == ICM_20948_Stat_Ok);
  assert(driver.snapshot().startup.settleCode == ICM_20948_Stat_NoData);
  assert(!driver.snapshot().initialized && driver.snapshot().sampleSeq == 0);

  ICM_20948_I2C::filterStatus = ICM_20948_Stat_Ok;
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  clockMs += 250;
  driver.update();
  assert(driver.snapshot().initialized && !driver.snapshot().hasSample);
  driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq == 1);
  const auto firstSampleMillis = clockMs;
  assert(driver.snapshot().startup.firstSampleMs == firstSampleMillis);
  clockMs += 20;
  driver.update();
  assert(driver.snapshot().startup.firstSampleMs == firstSampleMillis);
  assert(!std::strcmp(driver.snapshot().startup.firstFailure, "PROBE_NACK_ADDR"));

  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
void addressOnlyProbeFails() {
  for (unsigned target : {0U, 1U}) {
    Wire = {};
    ICM_20948_I2C::beginCalls = 0;
    clockMs = 0;
    Drivers::ImuDriver driver;
    Wire.probeCodes = {2, 2};
    Wire.directIds[target] = 0xEA;
    driver.begin();
    assert(driver.snapshot().connected && !driver.snapshot().initialized);
    assert(Wire.unexpectedAddresses == 0);
    assert(Wire.bankWrites[target] == 1 && Wire.bankWrites[1-target] == 0);
    assert(ICM_20948_I2C::beginCalls == 1 && ICM_20948_I2C::lastAd0 == bool(target));
    clockMs += 250;
    driver.update();
    assert(driver.snapshot().initialized && !driver.snapshot().valid);
    driver.update();
    const auto sample = driver.snapshot();
    assert(sample.valid && sample.sampleSeq == 1);
    assert(sample.startup.probeCodes[0] == 2 && sample.startup.probeCodes[1] == 2);
    assert(sample.startup.directIds[target] == 0xEA);
    assert(sample.startup.identities[target] == 0xEA);
  }
  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
void longDisconnectThenReconnect() {
  Drivers::ImuDriver driver;
  Wire.probeCodes = {2, 2};
  driver.begin();
  for (unsigned attempt = 1; attempt <= 15693; ++attempt) {
    const auto sample = driver.snapshot();
    assert(sample.startup.attempt == attempt);
    assert(!sample.connected && !sample.valid && !sample.hasSample && sample.sampleSeq == 0);
    assert(!std::strcmp(sample.readStatus, "PROBE_NACK_ADDR"));
    assert(Wire.directReads[0] == attempt && Wire.directReads[1] == attempt);
    assert(Wire.bankWrites[0] == 0 && Wire.bankWrites[1] == 0);
    clockMs += Config::IMU_RETRY_MS - 1;
    driver.update();
    assert(driver.snapshot().startup.attempt == attempt);
    if (attempt == 15693) Wire.directIds[1] = 0xEA;
    ++clockMs;
    driver.update();
  }
  assert(ICM_20948_I2C::beginCalls == 1);
  clockMs += 250;
  driver.update();
  driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq == 1);
  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
void rejectUnsafeRecovery() {
  Drivers::ImuDriver driver;
  Wire.probeCodes = {2, 2};
  Wire.directIds = {0x10, 0xEA};
  heldLowPin = Config::SCL_PIN;
  driver.begin();
  heldLowPin = -1;
  auto retry = [&]() {
    assert(!driver.snapshot().initialized && driver.snapshot().sampleSeq == 0);
    assert(ICM_20948_I2C::beginCalls == 0);
    clockMs += Config::IMU_RETRY_MS;
    driver.update();
  };
  for (uint8_t code : {4, 5}) {
    Wire.probeCodes[0] = code;
    retry();
  }
  assert(Wire.directReads[0] == 0 && Wire.directReads[1] == 0);
  Wire.probeCodes[0] = 2;
  Wire.identityByteAvailable = false;  // requestFrom returns 1 without a readable byte.
  retry();
  assert(driver.snapshot().startup.directIds[1] == -2);
  assert(Wire.bankWrites[0] == 0 && Wire.bankWrites[1] == 0);

  Wire.identityByteAvailable = true;
  Wire.identities[1] = 0x00;  // Candidate must also pass the bank 0 check.
  retry();
  assert(Wire.bankWrites[0] == 0 && Wire.bankWrites[1] == 1);
  assert(!std::strcmp(driver.snapshot().readStatus, "WHOAMI_BAD_ID"));
  Wire.identities[1] = 0xEA;
  retry();
  ICM_20948_I2C::settledId = 0x00;
  clockMs += 250;
  driver.update();
  assert(!std::strcmp(driver.snapshot().readStatus, "SETTLE_NO_ID"));
  assert(!driver.snapshot().valid && driver.snapshot().sampleSeq == 0);

  // A later normal ACK must preserve prior failure history, not stale fallback data.
  ICM_20948_I2C::settledId = 0xEA;
  Wire.probeCodes = {2, 0};
  clockMs += Config::IMU_RETRY_MS;
  driver.update();
  clockMs += 250;
  driver.update();
  driver.update();
  const auto sample = driver.snapshot();
  assert(sample.valid && sample.sampleSeq == 1);
  assert(sample.startup.directIds[0] == -1 && sample.startup.directIds[1] == -1);
  assert(!std::strcmp(sample.startup.firstFailure, "PROBE_NACK_ADDR"));
  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
// SparkFun caches the bank before its write is known to succeed. One rejected
// bank select used to leave the driver reading bank 2 until NO_SAMPLE_TIMEOUT (5 s).
void rejectedWritesDoNotLoseTheBank() {
  Drivers::ImuDriver driver;
  driver.begin();
  clockMs += 250;
  driver.update();
  auto poll = [&]() { clockMs += 20; driver.update(); return driver.snapshot(); };
  assert(poll().sampleSeq == 1);
  const unsigned settled = Wire.bankWrites[1];
  for (unsigned i = 2; i <= 50; ++i) assert(poll().sampleSeq == i);
  assert(Wire.bankWrites[1] == settled);  // No bank switch per sample.
  assert(std::abs(driver.snapshot().axes[3] - 1) < .0001f && std::abs(driver.snapshot().axes[5] - 3) < .0001f);

  // A failed read makes the bank unknown; a single rejected reselect is retried in the same poll.
  Wire.failReads = true;
  assert(poll().sampleSeq == 50 && driver.snapshot().i2c.readErrors == 1);
  Wire.failReads = false;
  Wire.sensorBank = 2;
  Wire.rejectWrites = 1;
  assert(poll().sampleSeq == 51);
  assert(driver.snapshot().i2c.writeErrors == 1 && driver.snapshot().i2c.writesLost == 0);
  assert(driver.snapshot().i2c.lastWriteCode == 2);

  // Every retry rejected: report the bank stage, then recover on the next poll.
  Wire.failReads = true;
  poll();
  Wire.failReads = false;
  Wire.sensorBank = 2;
  Wire.rejectWrites = 3;
  auto sample = poll();
  assert(sample.sampleSeq == 51 && sample.readError && !std::strcmp(sample.lastReadFailureStage, "bank"));
  assert(sample.i2c.writeErrors == 4 && sample.i2c.writesLost == 1);
  assert(poll().sampleSeq == 52 && !driver.snapshot().readError);

  // A bus timeout is not retried, so one poll never stacks several 20 ms waits.
  Wire.failReads = true;
  poll();
  Wire.failReads = false;
  Wire.rejectCode = 5;
  Wire.rejectWrites = 3;
  sample = poll();
  assert(sample.i2c.writeErrors == 5 && sample.i2c.lastWriteCode == 5 && Wire.rejectWrites == 2);
  Wire.rejectWrites = 0;
  assert(poll().sampleSeq == 53);

  // The sensor left bank 0 without any failed transfer.
  Wire.sensorBank = 2;
  assert(poll().sampleSeq == 53 && !std::strcmp(driver.snapshot().readStatus, "NO_NEW_DATA"));
  assert(poll().sampleSeq == 54);
  assert(ICM_20948_I2C::beginCalls == 1 && driver.snapshot().i2c.recoveries == 0);

  // Wrong full-scale readback must not be published with the +/-2 g scale.
  Wire = {};
  ICM_20948_I2C::accRange = 1;
  Drivers::ImuDriver wrongRange;
  wrongRange.begin();
  clockMs += 250;
  wrongRange.update();
  assert(!wrongRange.snapshot().initialized && !std::strcmp(wrongRange.snapshot().readStatus, "SETTLE_CFG_FAIL"));
  ICM_20948_I2C::accRange = gpm2;
  Wire = {};
  ICM_20948_I2C::beginCalls = 0;
  clockMs = 0;
}
int main() {
  retryAfterFailedWireEnd();
  retryAfterPartialWireBegin();
  startupStages();
  addressOnlyProbeFails();
  longDisconnectThenReconnect();
  rejectUnsafeRecovery();
  rejectedWritesDoNotLoseTheBank();
  Drivers::ImuDriver driver;
  ICM_20948_I2C::noMag=true; // Failed full begin can recover real six-axis mode.
  driver.begin(); clockMs+=250; driver.update();
  auto sample=driver.snapshot();
  assert(sample.initialized && !sample.hasSample && sample.lastUpdate==0 && sample.sampleSeq==0);
  clockMs+=20;driver.update();const auto initial=driver.snapshot();
  assert(initial.valid && initial.sampleSeq==1 && !initial.magValid);
  assert(initial.axes[0]==0 && std::abs(initial.axes[2]-9.80665f)<.0001f);
  Wire.ready=false;
  clockMs+=100;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.initialized && !std::strcmp(sample.readStatus,"NO_NEW_DATA"));
  assert(sample.lastUpdate==initial.lastUpdate && sample.sampleSeq==initial.sampleSeq);
  clockMs+=250;driver.update();sample=driver.snapshot();
  assert(!sample.valid && sample.initialized && sample.connected && sample.hasSample);
  assert(sample.sampleSeq==initial.sampleSeq && sample.lastUpdate==initial.lastUpdate);
  assert(ICM_20948_I2C::beginCalls==1); // 300-ms stale did not reinitialize.
  Wire.ready=true;clockMs+=20;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.sampleSeq==2 && sample.lastUpdate==clockMs);
  Wire.failReads=true;
  clockMs+=20;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.readError && sample.sampleSeq==2);
  assert(!std::strcmp(sample.lastReadFailureStage, "ready"));
  assert(sample.lastReadFailureCode == ICM_20948_Stat_NoData);
  const auto beforeError=sample;
  clockMs+=Config::IMU_RETRY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && !sample.connected && sample.readError);
  assert(sample.lastUpdate==beforeError.lastUpdate && sample.sampleSeq==beforeError.sampleSeq);
  assert(!std::strcmp(sample.readStatus,"BUS_ERROR_TIMEOUT"));
  Wire.failReads=false;
  clockMs+=20;driver.update();assert(ICM_20948_I2C::beginCalls==2); // Immediate bus recovery.
  clockMs+=250;driver.update();assert(driver.snapshot().lastUpdate==beforeError.lastUpdate);
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  Wire.failBurst=true;
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  assert(!std::strcmp(driver.snapshot().lastReadFailureStage, "agmt"));
  assert(driver.snapshot().lastReadFailureCode == ICM_20948_Stat_NoData);
  Wire.failBurst=false;
  Wire.ready=false;
  const auto beforeNoData=driver.snapshot();
  clockMs+=Config::IMU_NO_SAMPLE_RECOVERY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && sample.connected);
  assert(!std::strcmp(sample.readStatus,"NO_SAMPLE_TIMEOUT"));
  assert(sample.sampleSeq==beforeNoData.sampleSeq && sample.lastUpdate==beforeNoData.lastUpdate);
  clockMs+=20;driver.update();assert(ICM_20948_I2C::beginCalls==3); // Immediate no-sample recovery.
  clockMs+=250;driver.update();Wire.ready=true;clockMs+=20;driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq==4);
  std::cout<<"PASS: probe recovery, rejected I2C writes, identity checks, fresh/stale, I2C and no-sample backoff, real units, mag unavailable\n";
}
