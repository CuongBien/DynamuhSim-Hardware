#include "drivers/motor_driver.h"

#include <Arduino.h>
#include <algorithm>
#include "config/settings.h"

namespace Drivers {
bool MotorDriver::begin() {
  if (initialized_) {
    stop();
    return true;
  }
  commandedSpeed_ = appliedSpeed_ = 0;
  reversing_ = false;
  pinMode(config_.pins.pwm, OUTPUT);
  digitalWrite(config_.pins.pwm, LOW);
  pinMode(config_.pins.in1, OUTPUT);
  pinMode(config_.pins.in2, OUTPUT);
  digitalWrite(config_.pins.in1, LOW);
  digitalWrite(config_.pins.in2, LOW);
  if (!ledcAttachChannel(config_.pins.pwm, Config::PWM_HZ,
                         Config::PWM_BITS, config_.pwmChannel)) {
    // No PWM peripheral owns this pin on attach failure. Leave it disabled.
    digitalWrite(config_.pins.pwm, LOW);
    return false;
  }
  initialized_ = true;
  stop();
  return true;
}

void MotorDriver::setSpeed(int16_t speed) {
  if (!initialized_) return;
  commandedSpeed_ = std::clamp<int16_t>(speed, -Config::MAX_PWM, Config::MAX_PWM);
  update();
}

void MotorDriver::stop() {
  commandedSpeed_ = 0;
  reversing_ = false;
  if (initialized_) writeOutput(0);
}

void MotorDriver::update() {
  if (!initialized_) return;
  if (commandedSpeed_ == 0) {
    if (appliedSpeed_ != 0 || reversing_) stop();
    return;
  }
  const int16_t target = config_.invertDirection ? -commandedSpeed_ : commandedSpeed_;
  if (int32_t(appliedSpeed_) * target < 0) {
    writeOutput(0);
    stoppedAt_ = millis();
    reversing_ = true;
    return;
  }
  if (reversing_ && uint32_t(millis() - stoppedAt_) < Config::MOTOR_REVERSE_DEADTIME_MS) return;
  reversing_ = false;
  if (target != appliedSpeed_) writeOutput(target);
}

void MotorDriver::writeOutput(int16_t speed) {
  // Remove enable before changing IN1/IN2, including on stop.
  ledcWrite(config_.pins.pwm, 0);
  digitalWrite(config_.pins.in1, speed > 0 ? HIGH : LOW);
  digitalWrite(config_.pins.in2, speed < 0 ? HIGH : LOW);
  ledcWrite(config_.pins.pwm, speed < 0 ? -speed : speed);
  appliedSpeed_ = speed;
}
}
