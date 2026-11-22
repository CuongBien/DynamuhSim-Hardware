#pragma once
#include <array>
#include <cstdint>
#include "core/types.h"
#include "microros/config.h"

namespace MicroRos {

bool pidConfigured(const MicroRosConfig::PidConfig &p);

/// Per-wheel PI + feedforward velocity controller using encoder tick snapshots.
/// Pure C++ with no Arduino, FreeRTOS, or ROS dependencies so it can be host-tested.
class WheelPidBank {
 public:
  void reset();

  Core::WheelSpeeds update(const std::array<double, Core::WHEEL_COUNT> &targetRadPerSec,
                           bool active,
                           const std::array<int64_t, Core::WHEEL_COUNT> &ticks,
                           uint32_t nowMs,
                           const MicroRosConfig::EncoderCalibration &encCalib,
                           const MicroRosConfig::PidConfig &pidCalib,
                           int16_t maxPwm);

  const std::array<double, Core::WHEEL_COUNT> &filteredVelocity() const { return filteredVel_; }
  const std::array<double, Core::WHEEL_COUNT> &integrals() const { return integral_; }

 private:
  bool initialized_ = false;
  uint32_t lastUpdateMs_ = 0;
  std::array<int64_t, Core::WHEEL_COUNT> prevTicks_{};
  std::array<double, Core::WHEEL_COUNT> filteredVel_{};
  std::array<double, Core::WHEEL_COUNT> integral_{};
  Core::WheelSpeeds lastOutput_{};
};

}  // namespace MicroRos
