#pragma once
#include "Wire.h"
enum ICM_20948_Status_e { ICM_20948_Stat_Ok=0, ICM_20948_Stat_Err=1, ICM_20948_Stat_NoData=6 };
constexpr uint8_t ICM_20948_Internal_Acc=1, ICM_20948_Internal_Gyr=2;
constexpr uint8_t ICM_20948_Sample_Mode_Continuous=0, gpm2=0, dps250=0;
constexpr uint8_t acc_d23bw9_n34bw4=0, gyr_d11bw6_n17bw8=0;
struct ICM_20948_dlpcfg_t { uint8_t a=0,g=0; };
struct ICM_20948_fss_t { uint8_t a=0,g=0; };
class ICM_20948_I2C {
 public:
  inline static bool ready=true, noMag=false;
  inline static unsigned beginCalls=0;
  inline static bool lastAd0=false;
  inline static uint8_t settledId=0xEA;
  inline static ICM_20948_Status_e filterStatus=ICM_20948_Stat_Ok;
  inline static ICM_20948_Status_e transportStatus=ICM_20948_Stat_Ok,burstStatus=ICM_20948_Stat_Ok;
  ICM_20948_Status_e status=ICM_20948_Stat_Ok;
  struct { uint8_t magStat1=0,magStat2=0; } agmt;
  static ICM_20948_Status_e readReady(uint8_t reg,uint8_t *data,uint32_t len,void *) {
    if (reg!=0x1A || len!=1) return ICM_20948_Stat_Err;
    if (transportStatus==ICM_20948_Stat_Ok) *data=ready?1:0;
    return transportStatus;
  }
  struct Serif {
    ICM_20948_Status_e (*read)(uint8_t,uint8_t *,uint32_t,void *)=readReady;
    void *user=nullptr;
  } _serif;
  ICM_20948_Status_e begin(TwoWire &,bool ad0) {
    lastAd0=ad0;
    ++beginCalls; return status=noMag?ICM_20948_Stat_Err:ICM_20948_Stat_Ok;
  }
  uint8_t getWhoAmI() { status=ICM_20948_Stat_Ok; return settledId; }
  ICM_20948_Status_e checkID() { return status=ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setBank(uint8_t) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e sleep(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e lowPower(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e i2cMasterEnable(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setSampleMode(uint8_t,uint8_t) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setFullScale(uint8_t,ICM_20948_fss_t) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setDLPFcfg(uint8_t,ICM_20948_dlpcfg_t) { return status=filterStatus; }
  ICM_20948_Status_e enableDLPF(uint8_t,bool) { return ICM_20948_Stat_Ok; }
  void getAGMT() { status=burstStatus; }
  float accX() { return 0; } float accY() { return 0; } float accZ() { return 1000; }
  float gyrX() { return 1; } float gyrY() { return 2; } float gyrZ() { return 3; }
  float magX() { return 0; } float magY() { return 0; } float magZ() { return 0; }
};
