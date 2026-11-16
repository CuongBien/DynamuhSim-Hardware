#pragma once

#include "core/types.h"

namespace Config {
// Source: DynamuhSim_Tang1_SoDoNoiChan.md, sections 0 and 9.
// Physical FL, FR, RL, RR. Driver #1 = right; driver #2 = left.
inline constexpr std::array<Core::MotorPins, Core::WHEEL_COUNT> MOTOR_PINS = {{
    {14, 8, 9}, // FL: L298N #2 A
    {12, 4, 5}, // FR: L298N #1 A
    {15, 10, 11}, // RL: L298N #2 B
    {13, 6, 7}, // RR: L298N #1 B
}};
inline constexpr uint8_t SDA_PIN = 16;
inline constexpr uint8_t SCL_PIN = 17;

constexpr bool activePinsAreUnique() {
  std::array<uint8_t, Core::WHEEL_COUNT * 3 + 2> pins{};
  for (std::size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    pins[i * 3] = MOTOR_PINS[i].pwm;
    pins[i * 3 + 1] = MOTOR_PINS[i].in1;
    pins[i * 3 + 2] = MOTOR_PINS[i].in2;
  }
  pins[pins.size() - 2] = SDA_PIN;
  pins[pins.size() - 1] = SCL_PIN;
  for (std::size_t i = 0; i < pins.size(); ++i)
    for (std::size_t j = i + 1; j < pins.size(); ++j)
      if (pins[i] == pins[j]) return false;
  return true;
}
static_assert(activePinsAreUnique(), "Motor/I2C GPIO conflict");

// The Markdown encoder table is provisional, including GPIO35-38. Do not
// activate those pins until board, wiring and signal levels are verified.
inline constexpr std::array<Core::EncoderPins, Core::WHEEL_COUNT> ENCODER_PINS = {{
    {-1, -1}, {-1, -1}, {-1, -1}, {-1, -1}
}};
}
