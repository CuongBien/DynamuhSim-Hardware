#pragma once
#include "communication/command_lease.h"
#include "microros/config.h"

namespace MicroRos {
bool calibrated(const MicroRosConfig::Calibration &c);
bool mix(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
         Core::WheelSpeeds &output);
bool mixWheelTargets(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
                     std::array<double, Core::WHEEL_COUNT> &targetsRadPerSec);
constexpr double degreesToRadians(double degrees) {
  return degrees * 0.017453292519943295;
}
// Pure mailbox/deadman policy; caller holds its short critical section.
// No ROS, GPIO, I2C, Serial or allocation inside this policy.
class Control {
 public:
  void connect();
  void disconnect(const char *reason);
  bool command(double vx, double vy, double wz, uint32_t now,
               const MicroRosConfig::Calibration &c);
  Core::WheelSpeeds tick(uint32_t now, bool enabled,
                        const MicroRosConfig::Calibration &c);
  bool tickTargets(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c,
                   std::array<double, Core::WHEEL_COUNT> &targetsRadPerSec);
  void reject(const char *reason);
  const char *reason() const { return reason_; }
  bool connected() const { return connected_; }
 private:
  bool updateLease(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c);
  bool connected_ = false, zeroSeen_ = false, leased_ = false;
  uint32_t received_ = 0;
  Core::WheelSpeeds duty_{};
  std::array<double, Core::WHEEL_COUNT> targetRadPerSec_{};
  const char *reason_ = "AGENT_DISCONNECTED";
};
}
