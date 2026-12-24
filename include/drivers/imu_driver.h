#pragma once
#include <ICM_20948.h>
#include "communication/types.h"

namespace Drivers {
// SparkFun's I2C write callback ignores Wire's result and always returns Ok. One
// rejected bank select then leaves setBank() caching a bank the sensor never
// selected, and every later read silently returns the wrong registers.
// This transport reports the real result, retries rejected writes and drops the
// cached bank after any failure so that the next setBank() is sent again.
class CheckedIcm20948 : public ICM_20948_I2C {
 public:
  ICM_20948_Status_e beginChecked(TwoWire &wire, bool ad0);  // Use instead of begin().
  bool cacheRanges();               // Verify full-scale ranges once, then stay in bank 0.
  ICM_20948_Status_e readSample();  // Fill agmt from bank 0 only.
  void forgetBank();                // Make the next setBank() write to the sensor.
  Communication::I2cStats stats{};
 private:
  static ICM_20948_Status_e writeChecked(uint8_t reg, uint8_t *data, uint32_t len, void *user);
  static ICM_20948_Status_e readChecked(uint8_t reg, uint8_t *data, uint32_t len, void *user);
};

// The caller owns I2C in one task; consumers receive a copied snapshot.
class ImuDriver {
 public:
  void begin();
  void update();
  Communication::ImuReading snapshot() const;
 private:
  bool beginBus();
  bool busFailure(const char *status);
  bool configureFilter();
  bool configureBmi088();
  bool startSixAxis();
  void probeImu();
  void updateBmi088(uint32_t now);
  void readFailure(const char *stage, int code);
  void recover(const char *reason);
  void logDiagnostics();
  CheckedIcm20948 imu;
  Communication::ImuStartupDiagnostics startup;
  bool wireNeedsEnd = false, busReady = false, imuInitialized = false, sampleValid = false;
  bool hasSample = false, magValid = false, magAvailable = false, errorLogged = false;
  bool settling = false;
  bool identityKnown = false, readError = false, failurePending = false;
  bool isBmi088 = false;
  ICM_20948_Status_e startupStatus = ICM_20948_Stat_Err;
  uint32_t settledFrom = 0;
  uint8_t imuAddress = 0, bmiAccAddress = 0;
  uint32_t lastSample = 0, lastMag = 0, lastProbe = 0, lastErrorLog = 0;
  uint32_t sampleSeq = 0, initializedAt = 0, firstFailure = 0;
  uint32_t lastDiagnostic = 0, updates = 0, previousUpdate = 0, maxUpdateGap = 0;
  bool diagnosticLogged = false;
  int readCode = 0;
  const char *lastReadFailureStage = nullptr;
  int lastReadFailureCode = -1;
  const char *readStatus = "INITIALIZING";
  float readings[9] = {};
};
}
