#pragma once
#include "config/pins.h"

// Test environment ONLY. Confirm the actual module's memory pin allocation and
// measured A/B voltage/output type before setting BOTH confirmations to 1.
// A 5-V encoder supply does not prove its output is safe for ESP32-S3.
#ifndef DYNAMUHSIM_TEST_ENCODER_GPIO_CONFIRMED
#define DYNAMUHSIM_TEST_ENCODER_GPIO_CONFIRMED 1
#endif
#ifndef DYNAMUHSIM_TEST_ENCODER_LEVELS_CONFIRMED
#define DYNAMUHSIM_TEST_ENCODER_LEVELS_CONFIRMED 1
#endif
namespace EncoderTestConfig {
inline constexpr bool ENABLED = DYNAMUHSIM_TEST_ENCODER_GPIO_CONFIRMED &&
                                DYNAMUHSIM_TEST_ENCODER_LEVELS_CONFIRMED;
// Sole test mapping, indexed by physical FL, FR, RL, RR. GPIO35-37 may belong
// to Octal flash/PSRAM; board ID alone cannot establish availability.
inline constexpr std::array<Core::EncoderPins, Core::WHEEL_COUNT> PINS = {{
    {1, 2}, {35, 36}, {18, 21}, {37, 38}
}};
inline constexpr uint32_t LOG_PERIOD_MS = 500;
// Verified x4 signed counts per OUTPUT shaft revolution AFTER the gearbox.
// Zero = unverified, RPM must be N/A. Do not infer from GA25/PPR/gear ratio.
inline constexpr uint32_t COUNTS_PER_OUTPUT_REVOLUTION = 0;

constexpr bool mappingHasNoKnownConflicts() {
  std::array<int8_t, Core::WHEEL_COUNT * 2> pins{};
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    pins[i * 2] = PINS[i].a; pins[i * 2 + 1] = PINS[i].b;
  }
  for (size_t i = 0; i < pins.size(); ++i) {
    if (pins[i] < 0 || pins[i] > 48 || pins[i] == Config::SDA_PIN || pins[i] == Config::SCL_PIN) return false;
    for (const auto &motor : Config::MOTOR_PINS)
      if (pins[i] == motor.pwm || pins[i] == motor.in1 || pins[i] == motor.in2) return false;
    for (size_t j = i + 1; j < pins.size(); ++j) if (pins[i] == pins[j]) return false;
  }
  return true; // Software conflicts only; does NOT confirm module/voltage safety.
}
static_assert(mappingHasNoKnownConflicts(), "Encoder test GPIO conflict");
}
