#pragma once
#include "core/types.h"

namespace Communication {
struct AcceptedCommand {
  Core::WheelSpeeds speeds{};
  uint32_t expiresAt = 0;
  Core::Motion motion = Core::Motion::STOP;
  uint64_t seq = 0;
};
struct ImuStartupDiagnostics {
  uint32_t attempt = 0;
  uint32_t firstSampleMs = 0;
  // Per-attempt values. Address entries are ordered 0x68, 0x69; -1 means unavailable.
  int sda = -1, scl = -1;
  std::array<int, 2> probeCodes{{-1, -1}};
  // Register 0 read before bank selection: -1 skipped, -2 no complete byte.
  std::array<int, 2> directIds{{-1, -1}};
  std::array<int, 2> bankCodes{{-1, -1}};
  std::array<int, 2> pointerCodes{{-1, -1}};
  std::array<int, 2> receivedBytes{{-1, -1}};
  std::array<int, 2> identities{{-1, -1}};
  int beginCode = -1, settleCode = -1;
  const char *firstFailure = nullptr;
};
// Counts since boot. Growth points at IMU wiring, pull-ups or supply, not the UART.
struct I2cStats {
  uint32_t writeErrors = 0;  // Rejected write attempts, including ones that a retry fixed.
  uint32_t writesLost = 0;   // Writes still rejected after the last retry.
  uint32_t readErrors = 0;   // Incomplete reads.
  uint32_t recoveries = 0;   // Full bus recoveries followed by a new probe.
  int lastWriteCode = 0;     // Wire code of the last rejected write: 2 NACK, 5 timeout.
};
struct ImuReading {
  bool connected = false, valid = false, hasSample = false, magValid = false;
  bool initialized = false, readError = false;
  uint32_t sampleSeq = 0;
  const char *readStatus = "INITIALIZING";
  uint32_t lastUpdate = 0, lastMag = 0;
  std::array<float, 9> axes{};
  ImuStartupDiagnostics startup{};
  const char *lastReadFailureStage = nullptr;
  int lastReadFailureCode = -1;
  I2cStats i2c{};
};
struct RobotSnapshot {
  ImuReading imu{};
  Core::WheelSpeeds commanded{};
  Core::WheelSpeeds applied{}; // Signed electrical duty, not measured wheel speed.
  Core::RobotState state = Core::RobotState::STOPPED;
  const char *stopReason = "Boot STOP";
  const char *error = nullptr; // Static string literals only; no dangling pointers.
};
struct Callbacks {
  void (*apply)(const AcceptedCommand &, uint32_t generation);
  void (*stop)(const char *reason);
  RobotSnapshot (*snapshot)();
};
}
