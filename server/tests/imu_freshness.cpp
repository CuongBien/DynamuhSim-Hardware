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
int main() {
  retryAfterFailedWireEnd();
  retryAfterPartialWireBegin();
  startupStages();
  Drivers::ImuDriver driver;
  ICM_20948_I2C::noMag=true; // Failed full begin can recover real six-axis mode.
  driver.begin(); clockMs+=250; driver.update();
  auto sample=driver.snapshot();
  assert(sample.initialized && !sample.hasSample && sample.lastUpdate==0 && sample.sampleSeq==0);
  clockMs+=20;driver.update();const auto initial=driver.snapshot();
  assert(initial.valid && initial.sampleSeq==1 && !initial.magValid);
  assert(initial.axes[0]==0 && std::abs(initial.axes[2]-9.80665f)<.0001f);
  ICM_20948_I2C::ready=false;
  clockMs+=100;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.initialized && !std::strcmp(sample.readStatus,"NO_NEW_DATA"));
  assert(sample.lastUpdate==initial.lastUpdate && sample.sampleSeq==initial.sampleSeq);
  clockMs+=250;driver.update();sample=driver.snapshot();
  assert(!sample.valid && sample.initialized && sample.connected && sample.hasSample);
  assert(sample.sampleSeq==initial.sampleSeq && sample.lastUpdate==initial.lastUpdate);
  assert(ICM_20948_I2C::beginCalls==1); // 300-ms stale did not reinitialize.
  ICM_20948_I2C::ready=true;clockMs+=20;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.sampleSeq==2 && sample.lastUpdate==clockMs);
  ICM_20948_I2C::transportStatus=ICM_20948_Stat_NoData;
  clockMs+=20;driver.update();sample=driver.snapshot();
  assert(sample.valid && sample.readError && sample.sampleSeq==2);
  assert(!std::strcmp(sample.lastReadFailureStage, "ready"));
  assert(sample.lastReadFailureCode == ICM_20948_Stat_NoData);
  const auto beforeError=sample;
  clockMs+=Config::IMU_RETRY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && !sample.connected && sample.readError);
  assert(sample.lastUpdate==beforeError.lastUpdate && sample.sampleSeq==beforeError.sampleSeq);
  assert(!std::strcmp(sample.readStatus,"BUS_ERROR_TIMEOUT"));
  ICM_20948_I2C::transportStatus=ICM_20948_Stat_Ok;
  clockMs+=20;driver.update();assert(ICM_20948_I2C::beginCalls==2); // Immediate bus recovery.
  clockMs+=250;driver.update();assert(driver.snapshot().lastUpdate==beforeError.lastUpdate);
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  ICM_20948_I2C::burstStatus=ICM_20948_Stat_NoData;
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  assert(!std::strcmp(driver.snapshot().lastReadFailureStage, "agmt"));
  assert(driver.snapshot().lastReadFailureCode == ICM_20948_Stat_NoData);
  ICM_20948_I2C::burstStatus=ICM_20948_Stat_Ok;
  ICM_20948_I2C::ready=false;
  const auto beforeNoData=driver.snapshot();
  clockMs+=Config::IMU_NO_SAMPLE_RECOVERY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && sample.connected);
  assert(!std::strcmp(sample.readStatus,"NO_SAMPLE_TIMEOUT"));
  assert(sample.sampleSeq==beforeNoData.sampleSeq && sample.lastUpdate==beforeNoData.lastUpdate);
  clockMs+=20;driver.update();assert(ICM_20948_I2C::beginCalls==3); // Immediate no-sample recovery.
  clockMs+=250;driver.update();ICM_20948_I2C::ready=true;clockMs+=20;driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq==4);
  std::cout<<"PASS: fresh/stale, unchanged timestamps/count, I2C and no-sample recovery/backoff, real units, mag unavailable\n";
}
