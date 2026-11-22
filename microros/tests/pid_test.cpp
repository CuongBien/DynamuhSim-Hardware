#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include "microros/control.h"
#include "microros/wheel_pid.h"

namespace {
bool approx(double a, double b, double tol = 1e-3) { return std::abs(a - b) <= tol; }
}  // namespace

int main() {
  using namespace MicroRos;
  using namespace MicroRosConfig;

  // 1. 6-direction mecanum target mixing (vx, vy, wz).
  std::array<double, 4> targets{};
  const double forwardOmega = 0.20 / CALIBRATION.radiusM;
  assert(mixWheelTargets(0.20, 0.0, 0.0, CALIBRATION, targets));
  for (double w : targets) assert(approx(w, forwardOmega));

  assert(mixWheelTargets(-0.20, 0.0, 0.0, CALIBRATION, targets));
  for (double w : targets) assert(approx(w, -forwardOmega));

  // Strafe left (+vy): FL=-, FR=+, RL=+, RR=-
  assert(mixWheelTargets(0.0, 0.20, 0.0, CALIBRATION, targets));
  assert(approx(targets[0], -forwardOmega));
  assert(approx(targets[1], forwardOmega));
  assert(approx(targets[2], forwardOmega));
  assert(approx(targets[3], -forwardOmega));

  // CCW spin (+wz): left=-, right=+
  const double turnOmega = (CALIBRATION.halfLengthM + CALIBRATION.halfWidthM) * 1.0 / CALIBRATION.radiusM;
  assert(mixWheelTargets(0.0, 0.0, 1.0, CALIBRATION, targets));
  assert(approx(targets[0], -turnOmega));
  assert(approx(targets[1], turnOmega));
  assert(approx(targets[2], -turnOmega));
  assert(approx(targets[3], turnOmega));

  // Combined overload scales uniformly so peak wheel stays within maxWheelRadPerSec.
  assert(mixWheelTargets(CALIBRATION.maxVx, CALIBRATION.maxVy, CALIBRATION.maxWz, CALIBRATION, targets));
  for (double w : targets) assert(std::abs(w) <= CALIBRATION.wheelRadPerSecAtFullPwm[0] + 1e-6);

  // 2. Control lease + timeout + tickTargets gating.
  Control control;
  control.connect();
  assert(control.command(0.0, 0.0, 0.0, 100, CALIBRATION));
  assert(control.command(0.10, 0.0, 0.0, 110, CALIBRATION));
  assert(control.tickTargets(120, true, CALIBRATION, targets));
  assert(approx(targets[0], 0.10 / CALIBRATION.radiusM));

  // Timeout at COMMAND_MS resets active flag and zeros targets.
  assert(!control.tickTargets(110 + COMMAND_MS, true, CALIBRATION, targets));
  for (double w : targets) assert(w == 0.0);

  // 3. Simulated motor with ~95 PWM dead-zone breaking stiction and tracking 0.10 m/s.
  WheelPidBank pid;
  std::array<int64_t, 4> ticks{};
  std::array<double, 4> tickAccum{};
  const std::array<double, 4> slowTarget = {3.226, 3.226, 3.226, 3.226};
  uint32_t now = 1000;
  std::array<double, 4> wheelOmega{};
  Core::WheelSpeeds pwm{};

  // Run 2.0 seconds in 5 ms motorTask steps (PID updates every 20 ms).
  for (int step = 0; step < 400; ++step) {
    pwm = pid.update(slowTarget, true, ticks, now, ENCODER, PID, CALIBRATION.maxPwm);
    for (size_t i = 0; i < 4; ++i) {
      // Realistic bench plant: motor stays stalled until |pwm| >= 95,
      // then tracks ~29.3 rad/s full scale with kinetic friction offset.
      double steadyOmega = 0.0;
      if (std::abs(pwm[i]) >= 95 || (std::abs(wheelOmega[i]) > 0.2 && std::abs(pwm[i]) >= 45)) {
        const double sign = pwm[i] >= 0 ? 1.0 : -1.0;
        steadyOmega = sign * std::max(0.0, (std::abs(pwm[i]) - 35.0) / 220.0 * 29.3);
      }
      // First-order lag tau = 40 ms
      wheelOmega[i] += (steadyOmega - wheelOmega[i]) * (0.005 / 0.040);
      tickAccum[i] += wheelOmega[i] * 0.005 * (ENCODER.countsPerRev / (2.0 * M_PI));
      ticks[i] = static_cast<int64_t>(std::llround(tickAccum[i]));
    }
    now += 5;
  }

  for (size_t i = 0; i < 4; ++i) {
    assert(approx(wheelOmega[i], slowTarget[i], 0.25));
    assert(approx(pid.filteredVelocity()[i], slowTarget[i], 0.25));
    assert(pwm[i] >= 45 && pwm[i] <= 120);
  }

  // 4. Stop / !active / !enabled immediately outputs 0 PWM and resets integrals.
  pwm = pid.update({0.0, 0.0, 0.0, 0.0}, false, ticks, now, ENCODER, PID, CALIBRATION.maxPwm);
  for (size_t i = 0; i < 4; ++i) {
    assert(pwm[i] == 0);
    assert(pid.integrals()[i] == 0.0);
    assert(pid.filteredVelocity()[i] == 0.0);
  }

  // 5. Anti-windup under locked rotor (ticks stay constant while active).
  const std::array<double, 4> fastTarget = {29.0, 29.0, 29.0, 29.0};
  for (int step = 0; step < 200; ++step) {
    pwm = pid.update(fastTarget, true, ticks, now, ENCODER, PID, CALIBRATION.maxPwm);
    now += 20;
  }
  for (size_t i = 0; i < 4; ++i) {
    assert(pwm[i] == CALIBRATION.maxPwm);
    assert(pid.integrals()[i] <= PID.maxIntegralOutput + 1e-6);
  }

  // Re-verify disabled toggle cleanly outputs 0 and resets.
  PidConfig disabledPid = PID;
  disabledPid.enabled = false;
  pwm = pid.update(fastTarget, true, ticks, now, ENCODER, disabledPid, CALIBRATION.maxPwm);
  for (size_t i = 0; i < 4; ++i) {
    assert(pwm[i] == 0);
    assert(pid.integrals()[i] == 0.0);
  }

  std::cout << "pid_test passed\n";
  return 0;
}
