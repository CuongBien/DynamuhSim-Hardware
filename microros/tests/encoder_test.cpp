#include <cassert>
#include <cmath>
#include <iostream>
#include "microros/encoder.h"

int main() {
  MicroRos::Quadrature q;
  q.reset(0b00);
  // Forward sequence: 00 -> 01 -> 11 -> 10 -> 00 (+4 counts)
  q.edge(0b01);
  q.edge(0b11);
  q.edge(0b10);
  q.edge(0b00);
  assert(q.count == 4 && q.valid == 4 && q.invalid == 0);

  // Reverse sequence: 00 -> 10 -> 11 -> 01 -> 00 (-4 counts, net 0)
  q.edge(0b10);
  q.edge(0b11);
  q.edge(0b01);
  q.edge(0b00);
  assert(q.count == 0 && q.valid == 8 && q.invalid == 0);

  // Simultaneous 2-bit transition is invalid and must not change count.
  q.edge(0b11);
  assert(q.count == 0 && q.valid == 8 && q.invalid == 1 && q.ab == 0b11);

  // E03.2 physical calibration is active and valid on ENCODER.
  assert(MicroRos::encoderCalibrated(MicroRosConfig::ENCODER));
  MicroRosConfig::EncoderCalibration cal = MicroRosConfig::ENCODER;
  cal.confirmed = false;
  assert(!MicroRos::encoderCalibrated(cal));
  cal.confirmed = true;
  cal.countsPerRev = 0.0;
  assert(!MicroRos::encoderCalibrated(cal));
  cal.countsPerRev = 900.8;
  assert(MicroRos::encoderCalibrated(cal));

  cal.sign[1] = 0;
  assert(!MicroRos::encoderCalibrated(cal));
  cal.sign[1] = -1;
  assert(MicroRos::encoderCalibrated(cal));

  constexpr double pi = 3.14159265358979323846;
  assert(std::abs(MicroRos::ticksToRadians(1320, 1320.0) - 2.0 * pi) < 1e-12);
  assert(std::abs(MicroRos::ticksToRadians(-660, 1320.0) + pi) < 1e-12);
  assert(std::abs(MicroRos::ticksToVelocityRadPerSec(1320, 500, 1320.0) - 4.0 * pi) < 1e-12);
  assert(MicroRos::ticksToVelocityRadPerSec(100, 0, 1320.0) == 0.0);

  std::cout << "PASS: quadrature x4, invalid edge rejection, encoder calibration, rad & rad/s\n";
}
