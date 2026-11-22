#include "microros/control.h"
#include "config/settings.h"
#include <algorithm>
#include <cmath>

namespace MicroRos {
bool calibrated(const MicroRosConfig::Calibration &c) {
  const auto positive=[](double v) { return std::isfinite(v) && v > 0; };
  if (!c.confirmed || !positive(c.halfLengthM) || !positive(c.halfWidthM) ||
      !positive(c.radiusM) || !positive(c.maxVx) || !positive(c.maxVy) ||
      !positive(c.maxWz) || c.maxPwm <= 0 || c.maxPwm > Config::MAX_PWM) return false;
  for (double value : c.wheelRadPerSecAtFullPwm) if (!positive(value)) return false;
  return true;
}
namespace {
bool computeRimAndPeak(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
                       std::array<double, Core::WHEEL_COUNT> &rim, double &peakPwm) {
  if (!MicroRos::calibrated(c) || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
    return false;
  }
  vx = std::clamp(vx, -c.maxVx, c.maxVx);
  vy = std::clamp(vy, -c.maxVy, c.maxVy);
  wz = std::clamp(wz, -c.maxWz, c.maxWz);
  const double turn = (c.halfLengthM + c.halfWidthM) * wz;
  rim = {vx - vy - turn, vx + vy + turn, vx + vy - turn, vx - vy + turn};
  peakPwm = c.maxPwm;
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const double raw = rim[i] / c.radiusM / c.wheelRadPerSecAtFullPwm[i] * Config::MAX_PWM;
    if (!std::isfinite(raw)) return false;
    peakPwm = std::max(peakPwm, std::abs(raw));
  }
  return true;
}
}  // namespace

bool mix(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
         Core::WheelSpeeds &output) {
  output = {};
  std::array<double, Core::WHEEL_COUNT> rim{};
  double peak = 0;
  if (!computeRimAndPeak(vx, vy, wz, c, rim, peak)) return false;
  std::array<int32_t, 4> mixed{};
  for (size_t i = 0; i < 4; ++i) {
    const double raw = rim[i] / c.radiusM / c.wheelRadPerSecAtFullPwm[i] * Config::MAX_PWM;
    mixed[i] = static_cast<int32_t>(raw / peak * c.maxPwm);
  }
  output = Communication::normalizeWheelSpeeds(mixed); // common scaling; no invert here
  return true;
}
bool mixWheelTargets(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
                     std::array<double, Core::WHEEL_COUNT> &targetsRadPerSec) {
  targetsRadPerSec = {};
  std::array<double, Core::WHEEL_COUNT> rim{};
  double peak = 0;
  if (!computeRimAndPeak(vx, vy, wz, c, rim, peak)) return false;
  const double scale = static_cast<double>(c.maxPwm) / peak;
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    targetsRadPerSec[i] = (rim[i] / c.radiusM) * scale;
    if (!std::isfinite(targetsRadPerSec[i])) {
      targetsRadPerSec = {};
      return false;
    }
  }
  return true;
}
void Control::reject(const char *reason) {
  duty_ = {}; targetRadPerSec_ = {}; leased_ = zeroSeen_ = false; reason_ = reason;
}
void Control::connect() { connected_ = true; reject("WAITING_ZERO_CMD"); }
void Control::disconnect(const char *reason) { connected_ = false; reject(reason); }
bool Control::command(double vx, double vy, double wz, uint32_t now,
                      const MicroRosConfig::Calibration &c) {
  if (!connected_) { reject("AGENT_DISCONNECTED"); return false; }
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) {
    reject("INVALID_CMD"); return false;
  }
  if (vx==0 && vy==0 && wz==0) {
    reject("ZERO_CMD"); zeroSeen_ = true; return true;
  }
  if (!zeroSeen_) { reject("WAITING_ZERO_CMD"); return false; }
  if (!mix(vx, vy, wz, c, duty_) || !mixWheelTargets(vx, vy, wz, c, targetRadPerSec_)) {
    reject("UNCALIBRATED_OR_INVALID_MIX"); return false;
  }
  received_ = now; leased_ = true; reason_ = "none"; return true;
}
bool Control::updateLease(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c) {
  if (!connected_) return false;
  if (!enabled) { reject("MOTOR_DISABLED"); return false; }
  if (!calibrated(c)) { reason_ = "UNCALIBRATED"; return false; }
  if (leased_ && uint32_t(now-received_) >= MicroRosConfig::COMMAND_MS) reject("CMD_TIMEOUT");
  return leased_;
}
Core::WheelSpeeds Control::tick(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c) {
  return updateLease(now, enabled, c) ? duty_ : Core::WheelSpeeds{};
}
bool Control::tickTargets(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c,
                          std::array<double, Core::WHEEL_COUNT> &targetsRadPerSec) {
  if (!updateLease(now, enabled, c)) {
    targetsRadPerSec = {};
    return false;
  }
  targetsRadPerSec = targetRadPerSec_;
  return true;
}
}
