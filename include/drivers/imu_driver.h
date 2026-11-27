#pragma once
#include <ICM_20948.h>
#include "communication/types.h"

namespace Drivers {
// The Arduino loop is the sole I2C owner; network reads a copied snapshot.
class ImuDriver {
 public:
  void begin();
  void update();
  Communication::ImuReading snapshot() const;
 private:
  bool beginBus();
  bool configureFilter();
  bool startSixAxis();
  void probeImu();
  void readFailure(ICM_20948_Status_e code);
  void recover(const char *reason);
  void logDiagnostics();
  ICM_20948_I2C imu;
  bool wireStarted = false, busReady = false, imuInitialized = false, sampleValid = false;
  bool hasSample = false, magValid = false, magAvailable = false, errorLogged = false;
  bool settling = false;
  bool identityKnown = false, readError = false, failurePending = false;
  ICM_20948_Status_e startupStatus = ICM_20948_Stat_Err;
  uint32_t settledFrom = 0;
  uint8_t imuAddress = 0;
  uint32_t lastSample = 0, lastMag = 0, lastProbe = 0, lastErrorLog = 0;
  uint32_t sampleSeq = 0, initializedAt = 0, firstFailure = 0;
  uint32_t lastDiagnostic = 0, updates = 0, previousUpdate = 0, maxUpdateGap = 0;
  bool diagnosticLogged = false;
  int readCode = 0;
  const char *readStatus = "INITIALIZING";
  float readings[9] = {};
};
}
