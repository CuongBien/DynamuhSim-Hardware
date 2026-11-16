#pragma once
#include <array>
#include <cstdint>
#include "microros/config.h"

namespace MicroRos {

struct Quadrature {
  int64_t count = 0;
  uint64_t valid = 0;
  uint64_t invalid = 0;
  uint8_t ab = 0;

  void reset(uint8_t levels) {
    count = 0;
    valid = 0;
    invalid = 0;
    ab = levels & 3;
  }

  // x4 decode: each valid 1-bit edge increments or decrements count.
  void edge(uint8_t next) {
    next &= 3;
    const uint8_t changed = ab ^ next;
    if (!changed) return;
    if (changed == 3) {
      ++invalid;
    } else {
      count += ((ab >> 1) ^ (next & 1)) ? 1 : -1;
      ++valid;
    }
    ab = next;
  }
};

struct EncoderSample {
  bool active = false;
  bool calibrated = false;
  std::array<int64_t, Core::WHEEL_COUNT> ticks{};
  std::array<uint64_t, Core::WHEEL_COUNT> invalid{};
  std::array<double, Core::WHEEL_COUNT> positionRad{};
  std::array<double, Core::WHEEL_COUNT> velocityRadPerSec{};
};

bool encoderCalibrated(const MicroRosConfig::EncoderCalibration &c);
double ticksToRadians(int64_t ticks, double countsPerRev);
double ticksToVelocityRadPerSec(int64_t deltaTicks, uint32_t dtMs, double countsPerRev);

class EncoderBank {
 public:
  bool begin(const MicroRosConfig::EncoderCalibration &c);
  void resetVelocityBaseline(uint32_t nowMs);
  bool sample(uint32_t nowMs, const MicroRosConfig::EncoderCalibration &c, EncoderSample &out);
  void readTicks(const MicroRosConfig::EncoderCalibration &c,
                 std::array<int64_t, Core::WHEEL_COUNT> &ticks,
                 std::array<uint64_t, Core::WHEEL_COUNT> &invalid) const;
  bool initialized() const { return initialized_; }

 private:
  bool initialized_ = false;
  bool hasBaseline_ = false;
  uint32_t lastSampleMs_ = 0;
  std::array<int64_t, Core::WHEEL_COUNT> lastRawTicks_{};
};

}  // namespace MicroRos
