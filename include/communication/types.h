#pragma once
#include "core/types.h"

namespace Communication {
struct AcceptedCommand {
  Core::WheelSpeeds speeds{};
  uint32_t expiresAt = 0;
  Core::Motion motion = Core::Motion::STOP;
  uint64_t seq = 0;
};
struct ImuReading {
  bool connected = false, valid = false, hasSample = false, magValid = false;
  bool initialized = false, readError = false;
  uint32_t sampleSeq = 0;
  const char *readStatus = "INITIALIZING";
  uint32_t lastUpdate = 0, lastMag = 0;
  std::array<float, 9> axes{};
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
