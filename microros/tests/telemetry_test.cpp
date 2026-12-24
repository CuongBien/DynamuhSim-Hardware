#include <cassert>
#include <iostream>
#include "microros/telemetry.h"

using Schedule = MicroRos::TelemetrySchedule;
using Job = Schedule::Job;

void checkSchedule(uint32_t start) {
  Schedule schedule;
  schedule.start(start, true);
  unsigned idle=0, joint=0, diag=0, ping=0, sync=0;
  // Simulate a four-millisecond executor loop for 30 minutes. Idle passes publish IMU samples.
  for (uint32_t t=0; t<=1800000; t+=4) {
    const auto job=schedule.take(start+t);
    switch (job) {
      case Job::Joint: assert((t-25)%50 < 4); ++joint; break;
      case Job::Diagnostics: ++diag; break;
      case Job::Ping: ++ping; break;
      case Job::Sync: ++sync; break;
      case Job::Idle: ++idle; continue;
    }
    // No other operations pending at the same tick under normal load.
    assert(schedule.take(start+t)==Job::Idle);
  }
  assert(idle>1800000/4*9/10);  // Enough passes for a 100 Hz IMU.
  assert(joint==36000 && diag==1800 && ping==3600 && sync==360);
}

int main() {
  static_assert(MicroRosConfig::BAUD==921600);
  static_assert(MicroRosConfig::COMMAND_MS==300);
  static_assert(Config::IMU_SAMPLE_MS==10);
  checkSchedule(0);
  checkSchedule(UINT32_MAX-3000);

  Schedule schedule;
  schedule.start(0, true);
  // After a stall, each stream runs once and resumes its original phase.
  assert(schedule.take(165)==Job::Joint);
  assert(schedule.take(169)==Job::Idle);
  assert(schedule.take(175)==Job::Idle);
  assert(schedule.take(200)==Job::Idle);
  assert(schedule.take(225)==Job::Joint);

  schedule.start(0, false);
  assert(schedule.take(25)==Job::Joint);
  assert(schedule.take(50)==Job::Idle);
  assert(schedule.take(75)==Job::Joint);
  assert(schedule.take(100)==Job::Idle);
  assert(schedule.take(112)==Job::Sync);
  schedule.retrySync(137);
  for (unsigned t=138;t<237;++t) assert(schedule.take(t)!=Job::Sync);
  assert(schedule.take(237)==Job::Sync);
  for (unsigned t=238;t<4812;++t) assert(schedule.take(t)!=Job::Sync);
  assert(schedule.take(4812)==Job::Sync);

  MicroRos::PublishHealth imu, joint;
  assert(imu.record(false));
  assert(imu.record(true));
  assert(imu.record(false));
  assert(joint.record(true));
  assert(imu.record(false));
  assert(!imu.record(false));
  assert(imu.errors==4 && joint.errors==0);
  MicroRos::PublishHealth fast{15};
  for (int i=0;i<14;++i) assert(fast.record(false));
  assert(!fast.record(false) && fast.errors==15);
  // One missed reply must not stop IMU and joint stamps.
  constexpr int64_t ms=1000000, epoch=1790000000000000000LL;
  MicroRos::ClockSync clock;
  assert(!clock.usable(0) && clock.ageMs(0)==-1);
  assert(!clock.record(false,0,100*ms) && !clock.usable(100*ms));  // Never synced: no invented time.
  assert(clock.record(true,epoch,200*ms) && clock.epoch(200*ms)==epoch);
  assert(!clock.record(false,0,5200*ms));
  assert(clock.usable(5300*ms) && clock.epoch(5300*ms)==epoch+5100*ms && clock.ageMs(5300*ms)==5100);
  assert(clock.errors==2);
  constexpr int64_t limit=200*ms+MicroRos::ClockSync::HOLD_NS;
  assert(clock.usable(limit-1) && !clock.usable(limit));  // Give up before drift matters.
  assert(clock.record(true,epoch+31000*ms,limit+ms) && clock.usable(limit+ms));
  clock.reset();
  assert(!clock.usable(limit+ms));  // A new session needs its own reply.
  std::cout << "PASS: clock holdover, staggered telemetry, clock retry, rollover and per-topic failures\n";
}
