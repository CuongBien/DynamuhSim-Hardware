#include "microros/wheel_pid.h"
#include "microros/encoder.h"
#include <algorithm>
#include <cmath>

namespace MicroRos {

bool pidConfigured(const MicroRosConfig::PidConfig &p) {
  return p.enabled && p.periodMs > 0 && std::isfinite(p.kp) && p.kp >= 0.0 &&
         std::isfinite(p.ki) && p.ki >= 0.0 && std::isfinite(p.kff) && p.kff >= 0.0 &&
         std::isfinite(p.coulombFfPwm) && p.coulombFfPwm >= 0.0 &&
         std::isfinite(p.velAlpha) && p.velAlpha > 0.0 && p.velAlpha <= 1.0 &&
         std::isfinite(p.maxWheelRadPerSec) && p.maxWheelRadPerSec > 0.0 &&
         std::isfinite(p.maxIntegralOutput) && p.maxIntegralOutput >= 0.0;
}

void WheelPidBank::reset() {
  initialized_ = false;
  lastUpdateMs_ = 0;
  prevTicks_ = {};
  filteredVel_ = {};
  integral_ = {};
  lastOutput_ = {};
}

Core::WheelSpeeds WheelPidBank::update(
    const std::array<double, Core::WHEEL_COUNT> &targetRadPerSec,
    bool active,
    const std::array<int64_t, Core::WHEEL_COUNT> &ticks,
    uint32_t nowMs,
    const MicroRosConfig::EncoderCalibration &encCalib,
    const MicroRosConfig::PidConfig &pidCalib,
    int16_t maxPwm) {
  if (!active || !pidConfigured(pidCalib) || !encoderCalibrated(encCalib) || maxPwm <= 0) {
    reset();
    return {};
  }

  const double pwmLimit = static_cast<double>(maxPwm);

  if (!initialized_) {
    prevTicks_ = ticks;
    lastUpdateMs_ = nowMs;
    initialized_ = true;
    filteredVel_ = {};
    integral_ = {};
    lastOutput_ = {};
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      const double target = std::clamp(
          targetRadPerSec[i], -pidCalib.maxWheelRadPerSec, pidCalib.maxWheelRadPerSec);
      if (std::isfinite(target) && std::abs(target) >= 1e-4) {
        const double sign = target > 0.0 ? 1.0 : -1.0;
        const double ff = std::clamp(
            sign * pidCalib.coulombFfPwm + pidCalib.kff * target, -pwmLimit, pwmLimit);
        lastOutput_[i] = static_cast<int16_t>(std::lround(ff));
      }
    }
    return lastOutput_;
  }

  const uint32_t dtMs = nowMs - lastUpdateMs_;
  if (dtMs < pidCalib.periodMs) {
    return lastOutput_;
  }

  const double dtSec = static_cast<double>(std::min<uint32_t>(dtMs, 100U)) * 0.001;
  Core::WheelSpeeds nextOutput{};

  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const int64_t deltaTicks = ticks[i] - prevTicks_[i];
    const double rawVel = ticksToVelocityRadPerSec(deltaTicks, dtMs, encCalib.countsPerRev);
    filteredVel_[i] = pidCalib.velAlpha * rawVel + (1.0 - pidCalib.velAlpha) * filteredVel_[i];

    const double rawTarget = targetRadPerSec[i];
    if (!std::isfinite(rawTarget) || std::abs(rawTarget) < 1e-4) {
      integral_[i] = 0.0;
      nextOutput[i] = 0;
      continue;
    }

    const double target = std::clamp(rawTarget, -pidCalib.maxWheelRadPerSec, pidCalib.maxWheelRadPerSec);
    const double sign = target > 0.0 ? 1.0 : -1.0;
    const double error = target - filteredVel_[i];
    const double ffTerm = sign * pidCalib.coulombFfPwm + pidCalib.kff * target;
    const double pTerm = pidCalib.kp * error;

    // Conditional integration: avoid growing integral deeper into saturation.
    const double candidateIntegral = std::clamp(
        integral_[i] + pidCalib.ki * error * dtSec,
        -pidCalib.maxIntegralOutput,
        pidCalib.maxIntegralOutput);
    const double preSat = ffTerm + pTerm + candidateIntegral;
    const bool saturatingHigh = (preSat > pwmLimit) && (error > 0.0);
    const bool saturatingLow = (preSat < -pwmLimit) && (error < 0.0);
    if (!saturatingHigh && !saturatingLow) {
      integral_[i] = candidateIntegral;
    }

    const double total = std::clamp(ffTerm + pTerm + integral_[i], -pwmLimit, pwmLimit);
    nextOutput[i] = static_cast<int16_t>(std::lround(total));
  }

  prevTicks_ = ticks;
  lastUpdateMs_ = nowMs;
  lastOutput_ = nextOutput;
  return lastOutput_;
}

}  // namespace MicroRos
