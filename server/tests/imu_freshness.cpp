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
int main() {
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
  const auto beforeError=sample;
  clockMs+=Config::IMU_RETRY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && !sample.connected && sample.readError);
  assert(sample.lastUpdate==beforeError.lastUpdate && sample.sampleSeq==beforeError.sampleSeq);
  assert(!std::strcmp(sample.readStatus,"BUS_ERROR_TIMEOUT"));
  clockMs+=Config::IMU_RETRY_MS-1;driver.update();assert(ICM_20948_I2C::beginCalls==1);
  ICM_20948_I2C::transportStatus=ICM_20948_Stat_Ok;
  clockMs+=1;driver.update();assert(ICM_20948_I2C::beginCalls==2);
  clockMs+=250;driver.update();assert(driver.snapshot().lastUpdate==beforeError.lastUpdate);
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  ICM_20948_I2C::burstStatus=ICM_20948_Stat_NoData;
  clockMs+=20;driver.update();assert(driver.snapshot().sampleSeq==3);
  ICM_20948_I2C::burstStatus=ICM_20948_Stat_Ok;
  ICM_20948_I2C::ready=false;
  const auto beforeNoData=driver.snapshot();
  clockMs+=Config::IMU_NO_SAMPLE_RECOVERY_MS;driver.update();sample=driver.snapshot();
  assert(!sample.valid && !sample.initialized && sample.connected);
  assert(!std::strcmp(sample.readStatus,"NO_SAMPLE_TIMEOUT"));
  assert(sample.sampleSeq==beforeNoData.sampleSeq && sample.lastUpdate==beforeNoData.lastUpdate);
  clockMs+=Config::IMU_RETRY_MS-1;driver.update();assert(ICM_20948_I2C::beginCalls==2);
  clockMs+=1;driver.update();assert(ICM_20948_I2C::beginCalls==3);
  clockMs+=250;driver.update();ICM_20948_I2C::ready=true;clockMs+=20;driver.update();
  assert(driver.snapshot().valid && driver.snapshot().sampleSeq==4);
  std::cout<<"PASS: fresh/stale, unchanged timestamps/count, I2C and no-sample recovery/backoff, real units, mag unavailable\n";
}
