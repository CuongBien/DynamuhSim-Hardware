#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
#include "microros/control.h"

int main() {
  // Synthetic calibration for tests ONLY. Production defaults remain unconfigured.
  MicroRosConfig::Calibration c;
  assert(!MicroRos::calibrated(c));
  c.confirmed=true;c.halfLengthM=.1;c.halfWidthM=.1;c.radiusM=.05;
  c.wheelRadPerSecAtFullPwm={10,10,10,10};c.maxVx=c.maxVy=1;c.maxWz=2;c.maxPwm=64;
  assert(MicroRos::calibrated(c));
  const double commands[6][3]={{.1,0,0},{-.1,0,0},{0,.1,0},{0,-.1,0},{0,0,.5},{0,0,-.5}};
  const int signs[6][4]={{1,1,1,1},{-1,-1,-1,-1},{-1,1,1,-1},{1,-1,-1,1},{-1,1,-1,1},{1,-1,1,-1}};
  for (size_t n=0;n<6;++n) {
    Core::WheelSpeeds out;
    assert(MicroRos::mix(commands[n][0],commands[n][1],commands[n][2],c,out));
    for (size_t i=0;i<4;++i) assert(out[i]*signs[n][i]>0 && std::abs(out[i])<=64);
  }
  Core::WheelSpeeds out;
  assert(MicroRos::mix(1,.5,0,c,out));
  assert(out[1]==out[2] && out[0]==out[3]);
  assert(std::abs(out[1]-3*out[0])<=2); // Common normalization preserves ratios.
  auto limited=out;
  assert(MicroRos::mix(100,.5,0,c,out) && limited==out); // Velocity limit before mixer.
  assert(MicroRos::mix(0,0,0,c,out) && out==Core::WheelSpeeds{});
  for (double bad:{std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
    assert(!MicroRos::mix(bad,0,0,c,out) && out==Core::WheelSpeeds{});
    assert(!MicroRos::mix(0,bad,0,c,out));assert(!MicroRos::mix(0,0,bad,c,out));
  }
  MicroRos::Control gate;
  assert(!gate.command(.1,0,0,0,c));
  gate.connect();assert(!gate.command(.1,0,0,0,c)); // Reconnect requires zero first.
  assert(gate.command(0,0,0,0,c));assert(gate.command(.1,0,0,10,c));
  assert(gate.tick(309,true,c)!=Core::WheelSpeeds{});
  assert(gate.tick(310,true,c)==Core::WheelSpeeds{}); // Exactly 300 ms timeout.
  assert(!gate.command(.1,0,0,311,c)); // No old command resurrection after timeout.
  gate.command(0,0,0,312,c);assert(gate.command(.1,0,0,313,c));
  gate.disconnect("TEST_LOST");assert(gate.tick(314,true,c)==Core::WheelSpeeds{});
  gate.connect();assert(gate.tick(315,true,c)==Core::WheelSpeeds{});
  assert(!gate.command(.1,0,0,316,c));
  gate.command(0,0,0,317,c);gate.command(.1,0,0,318,c);
  assert(gate.tick(319,false,c)==Core::WheelSpeeds{});
  MicroRosConfig::Calibration missing;
  gate.connect();gate.command(0,0,0,1,missing);
  assert(!gate.command(.1,0,0,2,missing));
  assert(gate.tick(3,true,missing)==Core::WheelSpeeds{});
  gate.connect();gate.command(0,0,0,0xfffffff0U,c);
  gate.command(.1,0,0,0xfffffff0U,c);
  assert(gate.tick(0x110U,true,c)!=Core::WheelSpeeds{});
  assert(gate.tick(0x11cU,true,c)==Core::WheelSpeeds{}); // millis wrap
  assert(std::abs(MicroRos::degreesToRadians(180)-3.141592653589793)<1e-12);
  assert(std::abs(MicroRos::degreesToRadians(-90)+1.5707963267948966)<1e-12);

  // Verify V0.1 production CALIBRATION geometry and 6-direction sign/normalization.
  assert(MicroRos::calibrated(MicroRosConfig::CALIBRATION));
  assert(std::abs(MicroRosConfig::CALIBRATION.halfLengthM - 0.055) < 1e-12);
  assert(std::abs(MicroRosConfig::CALIBRATION.halfWidthM - 0.090) < 1e-12);
  assert(std::abs(MicroRosConfig::CALIBRATION.radiusM - 0.031) < 1e-12);
  for (size_t n=0;n<6;++n) {
    Core::WheelSpeeds prodOut;
    assert(MicroRos::mix(commands[n][0],commands[n][1],commands[n][2],MicroRosConfig::CALIBRATION,prodOut));
    for (size_t i=0;i<4;++i) assert(prodOut[i]*signs[n][i]>0 && std::abs(prodOut[i])<=255);
  }
  std::cout<<"PASS: six directions, zero, normalization, limits, NaN/Inf, disabled calibration, 300ms timeout, reconnect/no replay, gyro units\n";
}
