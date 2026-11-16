#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace Core {
// Physical order, independent of the order of the L298N boards/channels.
enum class Wheel : uint8_t { FL, FR, RL, RR, COUNT };
constexpr std::size_t WHEEL_COUNT = static_cast<std::size_t>(Wheel::COUNT);
constexpr std::size_t wheelIndex(Wheel wheel) { return static_cast<std::size_t>(wheel); }
constexpr const char *wheelName(Wheel wheel) {
  switch (wheel) {
    case Wheel::FL: return "FL";
    case Wheel::FR: return "FR";
    case Wheel::RL: return "RL";
    case Wheel::RR: return "RR";
    default: return "UNKNOWN";
  }
}

enum class Motion : uint8_t {
  STOP, FORWARD, BACKWARD, STRAFE_LEFT, STRAFE_RIGHT, ROTATE_LEFT, ROTATE_RIGHT
};
enum class RobotState : uint8_t { IDLE, MOVING, STOPPED, ERROR };

using WheelSpeeds = std::array<int16_t, WHEEL_COUNT>; // Signed logical PWM, -255..255.
struct MotorPins { uint8_t pwm, in1, in2; };
struct EncoderPins { int8_t a, b; }; // -1 means unverified/unassigned; never attach.
struct MotorConfig {
  Wheel wheel;
  MotorPins pins;
  uint8_t pwmChannel;
  bool invertDirection;
};
}
