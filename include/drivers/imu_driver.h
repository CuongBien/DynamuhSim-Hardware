#pragma once
#include <ICM_20948.h>
#include "communication/types.h"

namespace Drivers {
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
  ICM_20948_I2C imu;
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
