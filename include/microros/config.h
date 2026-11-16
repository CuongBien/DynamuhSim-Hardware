#pragma once
#include <array>
#include <cstdint>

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
    0.10,                      // halfLengthM: 10 cm (center to front/rear axle)
    0.10,                      // halfWidthM: 10 cm (center to left/right wheel)
    0.03,                      // radiusM: 30 mm radius (standard 60 mm Mecanum)
    {29.3, 29.3, 29.3, 29.3},  // wheelRadPerSecAtFullPwm: ~280 RPM at full duty
    0.5, 0.5, 1.5,             // maxVx, maxVy (m/s), maxWz (rad/s)
    102                        // maxPwm: 40% duty limit (102 / 255) for safe bench testing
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
}
