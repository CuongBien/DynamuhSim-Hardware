#pragma once

#include "core/types.h"

namespace Drivers {
// One L298N channel. Call from a single owning task after begin().
// Signed logical PWM; positive means wheel rolls the robot forward.
class MotorDriver {
 public:
  explicit constexpr MotorDriver(Core::MotorConfig config) : config_(config) {}
  MotorDriver(const MotorDriver &) = delete;
  MotorDriver &operator=(const MotorDriver &) = delete;

  bool begin();
  void setSpeed(int16_t speed);
  void stop(); // Coast: EN=0, IN1=IN2=LOW. Cancels any pending reversal.
  int16_t getCommandedSpeed() const { return commandedSpeed_; }
  // Last signed electrical PWM written, including zero during reversal deadtime.
  // Software output state, not a voltage/current or wheel-speed measurement.
  int16_t getAppliedSpeed() const { return appliedSpeed_; }
  bool isInitialized() const { return initialized_; }
  // Complete a pending reversal without delay(); call every motor control tick.
  void update();

 private:
  void writeOutput(int16_t electricalSpeed);
  const Core::MotorConfig config_;
  bool initialized_ = false;
  bool reversing_ = false;
  int16_t commandedSpeed_ = 0;
  int16_t appliedSpeed_ = 0;
  uint32_t stoppedAt_ = 0;
};
}
