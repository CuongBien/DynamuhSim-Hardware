#include <Arduino.h>
#include <array>
#include <cassert>
#include <iostream>
#include "communication/command_lease.h"
#include "config/settings.h"
#include "drivers/motor_driver.h"

// Host-only GPIO/clock fakes; link the real lease policy and MotorDriver.
static std::array<uint32_t, 64> duties{};
static std::array<uint8_t, 64> levels{};
static uint32_t now = 0;
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t pin, uint8_t value) { levels.at(pin) = value; }
bool ledcAttachChannel(uint8_t, uint32_t, uint8_t, uint8_t) { return true; }
bool ledcWrite(uint8_t pin, uint32_t duty) { duties.at(pin) = duty; return true; }
uint32_t millis() { return now; }

int main() {
  using namespace Communication;
  const std::string server = "11111111-1111-4111-8111-111111111111";
  const std::string epoch = "22222222-2222-4222-8222-222222222222";
  Drivers::MotorDriver fl(Config::MOTOR_CONFIGS[0]), fr(Config::MOTOR_CONFIGS[1]),
      rl(Config::MOTOR_CONFIGS[2]), rr(Config::MOTOR_CONFIGS[3]);
  Drivers::MotorDriver *motors[] = {&fl, &fr, &rl, &rr};
  for (auto *motor : motors) assert(motor->begin());
  CommandLease lease;
  RemoteCommand stop{server, epoch, 1, Core::Motion::STOP, 0, 0};
  RemoteCommand move{server, epoch, 2, Core::Motion::FORWARD, 25, 400};
  auto tick = [&](bool armed, bool ready, uint32_t sentGeneration, uint32_t generation) {
    Core::WheelSpeeds demanded{};
    if (commandUsable(lease.command(), sentGeneration, generation, ready, armed, now))
      demanded = lease.command().speeds;
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) motors[i]->setSpeed(demanded[i]);
  };
  auto check = [&](int expected) {
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      const int electrical = Config::MOTOR_CONFIGS[i].invertDirection ? -expected : expected;
      assert(motors[i]->getAppliedSpeed() == electrical);
      assert(duties[Config::MOTOR_PINS[i].pwm] == static_cast<uint32_t>(expected < 0 ? -expected : expected));
    }
  };
  assert(lease.accept(stop, 0, 0)); tick(true, true, 0, 0); check(0);
  now = 100;
  assert(lease.accept(move, now, now));
  assert(lease.command().motion == Core::Motion::FORWARD && lease.command().seq == 2);
  assert(lease.command().speeds == (Core::WheelSpeeds{63,63,63,63}));
  tick(false, true, 0, 0); check(0); // Accepted MOVE is not applied while disarmed.
  assert(Config::MOTOR_OUTPUT_ENABLED); // Operator authorized after standalone test.
  tick(Config::MOTOR_OUTPUT_ENABLED, true, 0, 0); check(63);
  // Simulate no completed HTTP/I2C operation for 600 ms; only motor ticks run.
  // This validates software deadlines, not physical RTOS scheduling jitter.
  for (now = 105; now <= 700; now += Config::MOTOR_CONTROL_PERIOD_MS) {
    tick(true, true, 0, 0);
    check(now < 500 ? 63 : 0);
  }
  now = 1000; move.seq = 3;
  assert(lease.accept(move, now, now));
  tick(true, true, 0, 0); check(63);
  tick(true, true, 0, 1); check(0); // Old response cannot cross generation.
  tick(true, false, 0, 0); check(0); // Communication failure stops immediately.
  lease.reset();
  assert(!lease.accept(move, now, now)); // Reconnect cannot replay a live old MOVE.
  stop.epoch = server; stop.seq = 4;
  assert(lease.accept(stop, now, now));
  tick(true, true, 1, 1); check(0);
  assert(lease.command().motion == Core::Motion::STOP && lease.command().seq == 4);
  assert(!lease.accept(move, now, now)); // Pre-STOP epoch revoked.
  assert(lease.accept(stop, now, now));
  move.epoch = stop.epoch; move.seq = 5;
  assert(lease.accept(move, now, now));
  tick(true, true, 1, 1); check(63);
  now += 50; stop.seq = 6;
  assert(lease.accept(stop, now, now));
  tick(true, true, 1, 1); check(0);
  assert(!lease.accept(move, now, now)); // Late MOVE after STOP is out of order.
  tick(true, true, 1, 1); check(0);
  // Requested target differs from written PWM during reversal deadtime.
  const int flPolarity = Config::MOTOR_CONFIGS[0].invertDirection ? -1 : 1;
  fl.setSpeed(80); assert(fl.getAppliedSpeed() == 80 * flPolarity);
  fl.setSpeed(-80);
  assert(fl.getCommandedSpeed() == -80 && fl.getAppliedSpeed() == 0);
  now += Config::MOTOR_REVERSE_DEADTIME_MS; fl.update();
  assert(fl.getAppliedSpeed() == -80 * flPolarity);
  fl.stop(); assert(fl.getAppliedSpeed() == 0);
  auto inverted = Config::MOTOR_CONFIGS[1]; inverted.invertDirection = true;
  Drivers::MotorDriver backwards(inverted);
  assert(backwards.begin()); backwards.setSpeed(80);
  assert(backwards.getCommandedSpeed() == 80 && backwards.getAppliedSpeed() == -80);
  backwards.stop();
  // Deployment matrix: logical robot signs remain unchanged; only the driver
  // converts left wheels to opposite electrical signs. No double inversion.
  const Core::Motion motions[] = {Core::Motion::FORWARD, Core::Motion::BACKWARD,
      Core::Motion::STRAFE_LEFT, Core::Motion::STRAFE_RIGHT,
      Core::Motion::ROTATE_LEFT, Core::Motion::ROTATE_RIGHT, Core::Motion::STOP};
  const Core::WheelSpeeds logicalSigns[] = {
      {1,1,1,1}, {-1,-1,-1,-1}, {-1,1,1,-1}, {1,-1,-1,1}, {-1,1,-1,1}, {1,-1,1,-1}, {0,0,0,0}};
  const Core::WheelSpeeds electricalSigns[] = {
      {-1,1,-1,1}, {1,-1,1,-1}, {1,1,-1,-1}, {-1,-1,1,1}, {1,1,1,1}, {-1,-1,-1,-1}, {0,0,0,0}};
  assert(Config::MOTOR_CONFIGS[0].invertDirection && !Config::MOTOR_CONFIGS[1].invertDirection &&
         Config::MOTOR_CONFIGS[2].invertDirection && !Config::MOTOR_CONFIGS[3].invertDirection);
  for (size_t row = 0; row < 7; ++row) {
    for (auto *motor : motors) motor->stop();
    const auto logical = wheelSpeeds(motions[row], 40); // PWM 102, no scaling change.
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      assert(logical[i] == logicalSigns[row][i] * 102);
      motors[i]->setSpeed(logical[i]);
      const int electrical = electricalSigns[row][i] * 102;
      const auto pins = Config::MOTOR_CONFIGS[i].pins;
      assert(motors[i]->getCommandedSpeed() == logical[i]);
      assert(motors[i]->getAppliedSpeed() == electrical);
      assert(duties[pins.pwm] == unsigned(electrical < 0 ? -electrical : electrical));
      assert(levels[pins.in1] == (electrical > 0 ? HIGH : LOW));
      assert(levels[pins.in2] == (electrical < 0 ? HIGH : LOW));
    }
  }
  // Each bit independently inverts exactly one physical wheel, exactly once.
  const Core::MotorPins physical[] = {{14,8,9}, {12,4,5}, {15,10,11}, {13,6,7}};
  for (unsigned mask = 0; mask < 16; ++mask) {
    auto configs = Config::MOTOR_CONFIGS;
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      assert(Core::wheelIndex(configs[i].wheel) == i);
      assert(configs[i].pins.pwm == physical[i].pwm && configs[i].pins.in1 == physical[i].in1 &&
             configs[i].pins.in2 == physical[i].in2);
      configs[i].invertDirection = (mask & (1u << i)) != 0;
    }
    Drivers::MotorDriver a(configs[0]), b(configs[1]), c(configs[2]), d(configs[3]);
    Drivers::MotorDriver *ordered[] = {&a,&b,&c,&d};
    for (auto *motor : ordered) assert(motor->begin());
    for (const int sign : {1,-1}) {
      for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
        const int logical = sign * (40 + int(i) * 20);
        ordered[i]->setSpeed(logical);
        now += Config::MOTOR_REVERSE_DEADTIME_MS;
        ordered[i]->update();
        const int expected = configs[i].invertDirection ? -logical : logical;
        assert(ordered[i]->getCommandedSpeed() == logical);
        assert(ordered[i]->getAppliedSpeed() == expected);
        assert(duties[physical[i].pwm] == unsigned(expected < 0 ? -expected : expected));
        assert(levels[physical[i].in1] == (expected > 0 ? HIGH : LOW));
        assert(levels[physical[i].in2] == (expected < 0 ? HIGH : LOW));
      }
    }
    for (auto *motor : ordered) motor->stop();
  }
  std::cout << "PASS: real driver chain, disarmed PWM zero, local expiry during stalled network, STOP, stale response, reconnect, applied versus requested PWM\n";
}
