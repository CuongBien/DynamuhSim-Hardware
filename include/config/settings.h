#pragma once

#include "config/pins.h"

namespace Config {
// Every ESP32 firmware and every host tool must use this rate. A mismatch with
// the micro-ROS Agent loses IMU, encoders and cmd_vel. See config.md, section 1.
inline constexpr uint32_t SERIAL_BAUD = 921600;
inline constexpr uint32_t COMMAND_TIMEOUT_MS = 400;
inline constexpr uint32_t MOTOR_CONTROL_PERIOD_MS = 5;
inline constexpr uint32_t MOTOR_REVERSE_DEADTIME_MS = 5;
// 100 Hz. One sample takes about 2.7 ms on the 100 kHz bus. The sensor low-pass
// filters (imu_driver.cpp) must stay below half of this rate.
inline constexpr uint32_t IMU_SAMPLE_MS = 10;
inline constexpr uint32_t IMU_STALE_MS = 300;
// Recovery is separate from freshness: 300 ms stale must not reset the IMU.
inline constexpr uint32_t IMU_NO_SAMPLE_RECOVERY_MS = 5000;
inline constexpr uint32_t I2C_HZ = 100000;
inline constexpr uint16_t I2C_TIMEOUT_MS = 20;
inline constexpr uint32_t IMU_RETRY_MS = 2000;
inline constexpr uint32_t IMU_ERROR_LOG_MS = 10000;
// Hardware motor test completed and operator authorized web control. This only
// permits fresh leased MOVE after STOP synchronization; boot remains PWM=0.
inline constexpr bool MOTOR_OUTPUT_ENABLED = true;
inline constexpr uint32_t PWM_HZ = 1000;
inline constexpr uint8_t PWM_BITS = 8;
inline constexpr int16_t MAX_PWM = 255;
// Reserved for core/logger in a later phase; no Serial output in the motor loop.
inline constexpr bool DEBUG_ENABLED = false;

inline constexpr bool ENCODERS_ENABLED = false;
// Quadrature counts per output-wheel revolution, including gearbox: unverified.
inline constexpr uint32_t ENCODER_COUNTS_PER_WHEEL_REV = 0;

// No automatic wheel test on boot. Individual wheel API is not implemented.
inline constexpr bool WHEEL_TEST_ENABLED = false;
inline constexpr uint8_t WHEEL_TEST_MAX_PERCENT = 25;
inline constexpr std::array<Core::MotorConfig, Core::WHEEL_COUNT> MOTOR_CONFIGS = {{
    // Shared by web firmware and motor-sequence CAL <wheel>. Logical + means
    // forward rolling, not shaft rotation viewed from outside. Operator observed
    // forward = left electrical -, right electrical +. Driver electrical + is
    // IN1=HIGH/IN2=LOW; invert is applied exactly once there, never in the mixer.
    {Core::Wheel::FL, MOTOR_PINS[0], 0, true},
    {Core::Wheel::FR, MOTOR_PINS[1], 1, false},
    {Core::Wheel::RL, MOTOR_PINS[2], 2, true},
    {Core::Wheel::RR, MOTOR_PINS[3], 3, false},
}};
constexpr bool motorOrderIsPhysical() {
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i)
    if (Core::wheelIndex(MOTOR_CONFIGS[i].wheel) != i) return false;
  return true;
}
static_assert(motorOrderIsPhysical(), "Motor config must remain FL, FR, RL, RR");
static_assert(COMMAND_TIMEOUT_MS + MOTOR_CONTROL_PERIOD_MS < 500,
              "Leave scheduling margin below the 500 ms watchdog requirement");
static_assert(PWM_BITS == 8 && MAX_PWM == 255, "Motor speeds use signed 8-bit duty");
}
