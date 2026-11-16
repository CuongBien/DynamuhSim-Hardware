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
bool mix(double vx, double vy, double wz, const MicroRosConfig::Calibration &c,
         Core::WheelSpeeds &output) {
  output = {};
  if (!calibrated(c) || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz)) return false;
  vx = std::clamp(vx, -c.maxVx, c.maxVx);
  vy = std::clamp(vy, -c.maxVy, c.maxVy);
  wz = std::clamp(wz, -c.maxWz, c.maxWz);
  const double turn = (c.halfLengthM+c.halfWidthM)*wz;
  const std::array<double, 4> rim = {vx-vy-turn, vx+vy+turn, vx+vy-turn, vx-vy+turn};
  std::array<double, 4> raw{};
  double peak = c.maxPwm;
  for (size_t i=0;i<4;++i) {
    raw[i] = rim[i]/c.radiusM/c.wheelRadPerSecAtFullPwm[i]*Config::MAX_PWM;
    if (!std::isfinite(raw[i])) return false;
    peak = std::max(peak, std::abs(raw[i]));
  }
  std::array<int32_t, 4> mixed{};
  for (size_t i=0;i<4;++i) mixed[i] = static_cast<int32_t>(raw[i]/peak*c.maxPwm);
  output = Communication::normalizeWheelSpeeds(mixed); // common scaling; no invert here
  return true;
}
void Control::reject(const char *reason) {
  duty_ = {}; leased_ = zeroSeen_ = false; reason_ = reason;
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
  if (!mix(vx, vy, wz, c, duty_)) { reject("UNCALIBRATED_OR_INVALID_MIX"); return false; }
  received_ = now; leased_ = true; reason_ = "none"; return true;
}
Core::WheelSpeeds Control::tick(uint32_t now, bool enabled, const MicroRosConfig::Calibration &c) {
  if (!connected_) return {};
  if (!enabled) { reject("MOTOR_DISABLED"); return {}; }
  if (!calibrated(c)) { reason_ = "UNCALIBRATED"; return {}; }
  if (leased_ && uint32_t(now-received_) >= MicroRosConfig::COMMAND_MS) reject("CMD_TIMEOUT");
  return leased_ ? duty_ : Core::WheelSpeeds{};
}
}
