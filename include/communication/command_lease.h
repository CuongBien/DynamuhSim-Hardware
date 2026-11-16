#pragma once
#include <string>
#include "communication/types.h"

namespace Communication {
struct RemoteCommand {
  std::string serverId, epoch;
  uint64_t seq = 0;
  Core::Motion motion = Core::Motion::STOP;
  int speed = 0;
  uint32_t ttl = 0;
};
// Pure C++ policy: no clocks, network, GPIO or Arduino dependencies.
class CommandLease {
 public:
  bool accept(const RemoteCommand &frame, uint32_t requestStarted, uint32_t now);
  void reset();
  const AcceptedCommand &command() const { return command_; }
  const char *error() const { return error_; }
 private:
  bool reject(const char *error);
  bool synchronized_ = false;
  RemoteCommand last_{};
  AcceptedCommand command_{};
  const char *error_ = nullptr;
};
bool parseMotion(const char *text, Core::Motion &motion);
const char *motionName(Core::Motion motion);
// Scale the entire vector together; preserve ratios within integer PWM rounding.
Core::WheelSpeeds normalizeWheelSpeeds(const std::array<int32_t, Core::WHEEL_COUNT> &mixed);
Core::WheelSpeeds wheelSpeeds(Core::Motion motion, int percent);
bool commandUsable(const AcceptedCommand &command, uint32_t requestGeneration,
                   uint32_t currentGeneration, bool ready, bool outputsEnabled, uint32_t now);
}
