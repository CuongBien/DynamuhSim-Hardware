#pragma once
#include <array>
#include <cstdint>
#include "core/types.h"

namespace MicroRosConfig {
// Configure measured OUTPUT-wheel parameters here, independently of web PWM.
// All zero defaults are deliberate: no motion until every value is verified.
struct Calibration {
  bool confirmed = false;
  double halfLengthM = 0, halfWidthM = 0, radiusM = 0;
  std::array<double, 4> wheelRadPerSecAtFullPwm{}; // measured, FL/FR/RL/RR
  double maxVx = 0, maxVy = 0, maxWz = 0; // m/s, m/s, rad/s
  int16_t maxPwm = 64; // duty cap, not a measured speed
};
inline constexpr Calibration CALIBRATION{
    true,                      // confirmed: unlock motion
    0.055,                     // halfLengthM: 5.5 cm (V0.1 center to front/rear axle)
    0.090,                     // halfWidthM: 9.0 cm (V0.1 center to left/right wheel)
    0.031,                     // radiusM: 31 mm radius (V0.1 62 mm Mecanum wheel)
    {29.3, 29.3, 29.3, 29.3},  // wheelRadPerSecAtFullPwm: ~280 RPM at full duty
    0.88, 0.88, 4.4,           // maxVx, maxVy (m/s), maxWz (rad/s) — full-scale open-loop range
    255                        // maxPwm: allow 0..100% duty controlled dynamically from Jetson cmd_vel
};
inline constexpr uint32_t COMMAND_MS = 300;
inline constexpr uint32_t BAUD = 115200;
// Imu is ~320+ bytes on the wire: 20 Hz leaves UART 115200 room for diagnostics.
// Sensor polling remains 20 ms; publish only the latest unreported sample.
inline constexpr uint32_t IMU_PUBLISH_MS = 50;
// false: Serial = native USB Hardware CDC/JTAG with this env's flags.
// true: existing board USB-UART bridge via Serial0; no new UART/GPIO wiring.
inline constexpr bool USE_UART0 = true;
inline constexpr std::array<const char *, 4> JOINT_NAMES = {
    "front_left_wheel_joint", "front_right_wheel_joint",
    "rear_left_wheel_joint", "rear_right_wheel_joint"};

struct EncoderCalibration {
  bool enabled = true;
  bool confirmed = false; // Set true only after verifying wheel signs and countsPerRev.
  std::array<Core::EncoderPins, Core::WHEEL_COUNT> pins{};
  std::array<int8_t, Core::WHEEL_COUNT> sign{1, 1, 1, 1}; // +1/-1 so forward roll is positive.
  double countsPerRev = 0.0; // x4 counts per output-wheel revolution; 0 = uncalibrated.
  uint32_t publishMs = 50; // 20 Hz to share 115200 UART cleanly with IMU & diagnostics.
};
inline constexpr EncoderCalibration ENCODER{
    true,
    true,                                       // E03.2 verified: 21-rev bench + 1m floor cross-check
    {{{1, 2}, {35, 36}, {18, 21}, {37, 38}}},   // FL, FR, RL, RR
    {-1, 1, -1, 1},                             // Forward rolling is positive
    900.8,                                      // x4 counts/rev (bench mean 900.8; 1m push 902.5)
    50};

struct PidConfig {
  bool enabled = true;
  uint32_t periodMs = 20;            // 50 Hz PID update inside 5 ms motorTask
  double kp = 10.0;                  // Proportional gain: PWM per (rad/s) error
  double ki = 45.0;                  // Integral gain: PWM per rad accumulated error
  double kff = 7.0;                  // Slope feedforward gain: PWM per target (rad/s)
  double coulombFfPwm = 80.0;        // Loaded friction offset FF to break ~95 PWM stiction quickly
  double velAlpha = 0.45;            // EMA smoothing factor on measured velocity (0..1]
  double maxWheelRadPerSec = 29.3;   // Target clamp (~280 RPM)
  double maxIntegralOutput = 180.0;  // Anti-windup clamp on integral PWM contribution
};
inline constexpr PidConfig PID{};
}
