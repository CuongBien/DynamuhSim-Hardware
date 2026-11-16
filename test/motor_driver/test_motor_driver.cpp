#include <Arduino.h>
#include <array>
#include <cassert>
#include <cstdio>
#include <limits>
#include <type_traits>
#include "config/settings.h"
#include "drivers/motor_driver.h"

namespace {
std::array<uint8_t, 64> modes{}, levels{};
std::array<uint32_t, 64> duties{};
std::array<int, 64> channels{};
uint32_t now = 0;
bool attachAllowed = true;
unsigned writes = 0;
void reset() {
  modes.fill(0); levels.fill(0); duties.fill(0); channels.fill(-1);
  now = 0; attachAllowed = true; writes = 0;
}
void expectCoast(const Core::MotorConfig &config) {
  assert(duties[config.pins.pwm] == 0);
  assert(levels[config.pins.in1] == LOW && levels[config.pins.in2] == LOW);
}
void expectDrive(const Core::MotorConfig &config, int speed) {
  const int electrical = config.invertDirection ? -speed : speed;
  assert(duties[config.pins.pwm] == static_cast<uint32_t>(electrical < 0 ? -electrical : electrical));
  assert(levels[config.pins.in1] == (electrical > 0 ? HIGH : LOW));
  assert(levels[config.pins.in2] == (electrical < 0 ? HIGH : LOW));
}
}

void pinMode(uint8_t pin, uint8_t mode) { modes.at(pin) = mode; }
void digitalWrite(uint8_t pin, uint8_t value) {
  assert(modes.at(pin) == OUTPUT);
  // Direction pins may only change after PWM was disabled.
  for (const auto &config : Config::MOTOR_CONFIGS)
    if (pin == config.pins.in1 || pin == config.pins.in2) assert(duties[config.pins.pwm] == 0);
  levels.at(pin) = value;
  ++writes;
}
bool ledcAttachChannel(uint8_t pin, uint32_t frequency, uint8_t resolution, uint8_t channel) {
  assert(frequency == 1000 && resolution == 8);
  if (!attachAllowed) return false;
  channels.at(pin) = channel;
  return true;
}
bool ledcWrite(uint8_t pin, uint32_t duty) {
  assert(channels.at(pin) >= 0);
  assert(duty <= 255);
  duties.at(pin) = duty;
  ++writes;
  return true;
}
uint32_t millis() { return now; }

int main() {
  static_assert(!std::is_copy_constructible_v<Drivers::MotorDriver>);
  // Check against the user's physical wiring, not L298N iteration order.
  constexpr Core::MotorPins expected[] = {{14,8,9}, {12,4,5}, {15,10,11}, {13,6,7}};
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const auto &config = Config::MOTOR_CONFIGS[i];
    assert(Core::wheelIndex(config.wheel) == i);
    assert(config.pins.pwm == expected[i].pwm && config.pins.in1 == expected[i].in1 && config.pins.in2 == expected[i].in2);
    for (bool invert : {false, true}) {
      reset();
      auto testConfig = config;
      testConfig.invertDirection = invert;
      Drivers::MotorDriver motor(testConfig);
      motor.setSpeed(90); motor.update(); motor.stop();
      assert(writes == 0 && motor.getCommandedSpeed() == 0);
      assert(motor.begin());
      assert(motor.isInitialized() && motor.getCommandedSpeed() == 0);
      expectCoast(testConfig);
      assert(channels[config.pins.pwm] == config.pwmChannel);
      motor.setSpeed(std::numeric_limits<int16_t>::max());
      assert(motor.getCommandedSpeed() == 255);
      expectDrive(testConfig, 255);
      motor.stop(); expectCoast(testConfig);
      motor.setSpeed(std::numeric_limits<int16_t>::min());
      assert(motor.getCommandedSpeed() == -255);
      expectDrive(testConfig, -255);
      assert(motor.begin()); // Reinitializing a running channel also stops it.
      expectCoast(testConfig);
      motor.setSpeed(80); expectDrive(testConfig, 80);
      motor.setSpeed(0); expectCoast(testConfig);
    }
  }

  reset();
  const auto config = Config::MOTOR_CONFIGS[0];
  Drivers::MotorDriver motor(config);
  assert(motor.begin());
  now = 100;
  motor.setSpeed(120);
  motor.setSpeed(-80);
  assert(motor.getCommandedSpeed() == -80);
  expectCoast(config);
  now += Config::MOTOR_REVERSE_DEADTIME_MS - 1;
  motor.setSpeed(-90); // Heartbeats may change target but cannot skip deadtime.
  expectCoast(config);
  ++now; motor.update(); expectDrive(config, -90);
  motor.setSpeed(120); expectCoast(config);
  motor.stop(); now += 100; motor.update(); expectCoast(config);
  assert(motor.getCommandedSpeed() == 0); // STOP cancels the pending command.

  motor.setSpeed(120);
  now = UINT32_MAX - 2;
  motor.setSpeed(-120);
  now = 1; motor.update(); expectCoast(config);
  now = 2; motor.update(); expectDrive(config, -120);
  motor.setSpeed(120); motor.setSpeed(0);
  now += 10; motor.update(); expectCoast(config);

  reset();
  attachAllowed = false;
  Drivers::MotorDriver failed(config);
  assert(!failed.begin());
  assert(!failed.isInitialized());
  expectCoast(config);
  const auto before = writes;
  failed.setSpeed(255); failed.update(); failed.stop();
  assert(writes == before && failed.getCommandedSpeed() == 0);
  attachAllowed = true;
  assert(failed.begin()); expectCoast(config);

  reset();
  Drivers::MotorDriver fl(Config::MOTOR_CONFIGS[0]), fr(Config::MOTOR_CONFIGS[1]),
      rl(Config::MOTOR_CONFIGS[2]), rr(Config::MOTOR_CONFIGS[3]);
  assert(fl.begin() && fr.begin() && rl.begin() && rr.begin());
  fr.setSpeed(25);
  expectDrive(Config::MOTOR_CONFIGS[1], 25);
  expectCoast(Config::MOTOR_CONFIGS[0]); expectCoast(Config::MOTOR_CONFIGS[2]); expectCoast(Config::MOTOR_CONFIGS[3]);
  std::puts("PASS: four-wheel mapping, startup coast, inversion, PWM limits, direction-write order, reversal deadtime, STOP cancellation, millis rollover, init failure/retry, channel independence");
}
