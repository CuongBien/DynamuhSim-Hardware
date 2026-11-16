#include "microros/encoder.h"
#include <cmath>

namespace MicroRos {
namespace {
constexpr double TWO_PI_RAD = 6.28318530717958647692;
}  // namespace

bool encoderCalibrated(const MicroRosConfig::EncoderCalibration &c) {
  if (!c.enabled || !c.confirmed || !std::isfinite(c.countsPerRev) || c.countsPerRev <= 0.0 ||
      c.publishMs == 0) {
    return false;
  }
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    if (c.pins[i].a < 0 || c.pins[i].b < 0 || c.pins[i].a == c.pins[i].b) return false;
    if (c.sign[i] != 1 && c.sign[i] != -1) return false;
  }
  return true;
}

double ticksToRadians(int64_t ticks, double countsPerRev) {
  if (!std::isfinite(countsPerRev) || countsPerRev <= 0.0) return 0.0;
  return static_cast<double>(ticks) * (TWO_PI_RAD / countsPerRev);
}

double ticksToVelocityRadPerSec(int64_t deltaTicks, uint32_t dtMs, double countsPerRev) {
  if (dtMs == 0 || !std::isfinite(countsPerRev) || countsPerRev <= 0.0) return 0.0;
  return (static_cast<double>(deltaTicks) * TWO_PI_RAD * 1000.0) /
         (countsPerRev * static_cast<double>(dtMs));
}

}  // namespace MicroRos

#ifdef ARDUINO
#include <Arduino.h>
#include "config/pins.h"

namespace MicroRos {
namespace {
struct Channel {
  uint8_t a = 0;
  uint8_t b = 0;
  Quadrature decoder;
};

Channel channels[Core::WHEEL_COUNT];
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

__attribute__((always_inline)) inline uint8_t readLevels(const Channel &ch) {
  return (digitalRead(ch.a) ? 2 : 0) | (digitalRead(ch.b) ? 1 : 0);
}

void ARDUINO_ISR_ATTR onEncoderEdge(void *arg) {
  auto &ch = *static_cast<Channel *>(arg);
  portENTER_CRITICAL_ISR(&encoderMux);
  ch.decoder.edge(readLevels(ch));
  portEXIT_CRITICAL_ISR(&encoderMux);
}

bool pinsValidAndSafe(const MicroRosConfig::EncoderCalibration &c) {
  std::array<int8_t, Core::WHEEL_COUNT * 2> used{};
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    used[i * 2] = c.pins[i].a;
    used[i * 2 + 1] = c.pins[i].b;
  }
  for (size_t i = 0; i < used.size(); ++i) {
    if (used[i] < 0 || used[i] > 48 || used[i] == Config::SDA_PIN || used[i] == Config::SCL_PIN) {
      return false;
    }
    for (const auto &motor : Config::MOTOR_PINS) {
      if (used[i] == motor.pwm || used[i] == motor.in1 || used[i] == motor.in2) return false;
    }
    for (size_t j = i + 1; j < used.size(); ++j) {
      if (used[i] == used[j]) return false;
    }
  }
  return true;
}
}  // namespace

bool EncoderBank::begin(const MicroRosConfig::EncoderCalibration &c) {
  initialized_ = false;
  hasBaseline_ = false;
  lastSampleMs_ = 0;
  lastRawTicks_ = {};
  if (!c.enabled || !pinsValidAndSafe(c)) return false;

  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    auto &ch = channels[i];
    ch.a = static_cast<uint8_t>(c.pins[i].a);
    ch.b = static_cast<uint8_t>(c.pins[i].b);
    pinMode(ch.a, INPUT);
    pinMode(ch.b, INPUT);
    portENTER_CRITICAL(&encoderMux);
    ch.decoder.reset(readLevels(ch));
    portEXIT_CRITICAL(&encoderMux);
    attachInterruptArg(ch.a, onEncoderEdge, &ch, CHANGE);
    attachInterruptArg(ch.b, onEncoderEdge, &ch, CHANGE);
  }
  initialized_ = true;
  return true;
}

void EncoderBank::resetVelocityBaseline(uint32_t nowMs) {
  if (!initialized_) return;
  portENTER_CRITICAL(&encoderMux);
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    lastRawTicks_[i] = channels[i].decoder.count;
  }
  portEXIT_CRITICAL(&encoderMux);
  lastSampleMs_ = nowMs;
  hasBaseline_ = true;
}

bool EncoderBank::sample(uint32_t nowMs, const MicroRosConfig::EncoderCalibration &c,
                         EncoderSample &out) {
  out = {};
  if (!initialized_ || !c.enabled) return false;

  std::array<int64_t, Core::WHEEL_COUNT> raw{};
  std::array<uint64_t, Core::WHEEL_COUNT> inv{};
  portENTER_CRITICAL(&encoderMux);
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    raw[i] = channels[i].decoder.count;
    inv[i] = channels[i].decoder.invalid;
  }
  portEXIT_CRITICAL(&encoderMux);

  const uint32_t dtMs = hasBaseline_ ? uint32_t(nowMs - lastSampleMs_) : 0;
  out.active = true;
  out.calibrated = encoderCalibrated(c);
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const int8_t sign = (c.sign[i] == -1) ? -1 : 1;
    out.ticks[i] = raw[i] * sign;
    out.invalid[i] = inv[i];
    if (out.calibrated) {
      out.positionRad[i] = ticksToRadians(out.ticks[i], c.countsPerRev);
      const int64_t deltaTicks = (raw[i] - lastRawTicks_[i]) * sign;
      out.velocityRadPerSec[i] = ticksToVelocityRadPerSec(deltaTicks, dtMs, c.countsPerRev);
    }
  }
  lastRawTicks_ = raw;
  lastSampleMs_ = nowMs;
  hasBaseline_ = true;
  return true;
}

void EncoderBank::readTicks(const MicroRosConfig::EncoderCalibration &c,
                            std::array<int64_t, Core::WHEEL_COUNT> &ticks,
                            std::array<uint64_t, Core::WHEEL_COUNT> &invalid) const {
  ticks = {};
  invalid = {};
  if (!initialized_ || !c.enabled) return;
  std::array<int64_t, Core::WHEEL_COUNT> raw{};
  portENTER_CRITICAL(&encoderMux);
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    raw[i] = channels[i].decoder.count;
    invalid[i] = channels[i].decoder.invalid;
  }
  portEXIT_CRITICAL(&encoderMux);
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const int8_t sign = (c.sign[i] == -1) ? -1 : 1;
    ticks[i] = raw[i] * sign;
  }
}

}  // namespace MicroRos
#endif
