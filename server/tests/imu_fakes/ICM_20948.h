#pragma once
#include "Wire.h"
enum ICM_20948_Status_e { ICM_20948_Stat_Ok=0, ICM_20948_Stat_Err=1, ICM_20948_Stat_NoData=6 };
constexpr uint8_t ICM_20948_Internal_Acc=1, ICM_20948_Internal_Gyr=2;
constexpr uint8_t ICM_20948_Sample_Mode_Continuous=0, gpm2=0, dps250=0;
constexpr uint8_t acc_d23bw9_n34bw4=0, gyr_d11bw6_n17bw8=0;
constexpr uint8_t ICM_20948_I2C_ADDR_AD0=0x68, ICM_20948_I2C_ADDR_AD1=0x69;
struct ICM_20948_dlpcfg_t { uint8_t a=0,g=0; };
struct ICM_20948_fss_t { uint8_t a=0,g=0; };
struct ICM_20948_axis3named_t { struct { int16_t x=0,y=0,z=0; } axes; };
struct ICM_20948_Serif_t {
  ICM_20948_Status_e (*write)(uint8_t,uint8_t *,uint32_t,void *)=nullptr;
  ICM_20948_Status_e (*read)(uint8_t,uint8_t *,uint32_t,void *)=nullptr;
  void *user=nullptr;
};
struct ICM_20948_Device_t {
  const ICM_20948_Serif_t *_serif=nullptr;
  bool _dmp_firmware_available=false,_firmware_loaded=false;
  uint8_t _last_bank=4,_last_mems_bank=4;
};
class ICM_20948_I2C {
 protected:
  ICM_20948_Device_t _device;
 public:
  inline static bool noMag=false;
  inline static unsigned beginCalls=0;
  inline static bool lastAd0=false;
  inline static uint8_t settledId=0xEA,accRange=gpm2;
  inline static ICM_20948_Status_e filterStatus=ICM_20948_Stat_Ok;
  TwoWire *_i2c=nullptr;
  uint8_t _addr=0;
  ICM_20948_Serif_t _serif;
  ICM_20948_Status_e status=ICM_20948_Stat_Ok;
  struct {
    ICM_20948_axis3named_t acc,gyr,mag;
    struct { int16_t val=0; } tmp;
    ICM_20948_fss_t fss;
    uint8_t magStat1=0,magStat2=0;
  } agmt;
  ICM_20948_Status_e startupDefault(bool) {
    lastAd0=_addr==ICM_20948_I2C_ADDR_AD1;
    ++beginCalls; return status=noMag?ICM_20948_Stat_Err:ICM_20948_Stat_Ok;
  }
  // Same order as the library: the bank is cached before the write is known to succeed.
  ICM_20948_Status_e setBank(uint8_t bank) {
    if (bank==_device._last_bank) return status=ICM_20948_Stat_Ok;
    _device._last_bank=bank;
    uint8_t value=uint8_t(bank<<4);
    return status=_device._serif->write(0x7F,&value,1,_device._serif->user);
  }
  uint8_t getWhoAmI() { status=ICM_20948_Stat_Ok; return settledId; }
  ICM_20948_Status_e checkID() { return status=ICM_20948_Stat_Ok; }
  ICM_20948_Status_e sleep(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e lowPower(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e i2cMasterEnable(bool) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setSampleMode(uint8_t,uint8_t) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setFullScale(uint8_t,ICM_20948_fss_t) { return ICM_20948_Stat_Ok; }
  ICM_20948_Status_e setDLPFcfg(uint8_t,ICM_20948_dlpcfg_t) { return status=filterStatus; }
  ICM_20948_Status_e enableDLPF(uint8_t,bool) { return ICM_20948_Stat_Ok; }
  void getAGMT() { if (setBank(0)==ICM_20948_Stat_Ok) setBank(2); agmt.fss={accRange,dps250}; }
  float accX() { return agmt.acc.axes.x/16.384f; } float accY() { return agmt.acc.axes.y/16.384f; }
  float accZ() { return agmt.acc.axes.z/16.384f; }
  float gyrX() { return agmt.gyr.axes.x/131.f; } float gyrY() { return agmt.gyr.axes.y/131.f; }
  float gyrZ() { return agmt.gyr.axes.z/131.f; }
  float magX() { return 0; } float magY() { return 0; } float magZ() { return 0; }
};
