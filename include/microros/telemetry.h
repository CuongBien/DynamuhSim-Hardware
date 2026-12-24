#pragma once
#include "microros/config.h"

namespace MicroRos {

// One operation per executor pass. Idle passes belong to the IMU, which is
// published as soon as a new sample exists: a second 10 ms timer would beat
// against the sampling task and lose samples. Keep periodic deadlines anchored to the
// session start even after UART stalls, skipping missed slots across millis wrap.
class TelemetrySchedule {
 public:
  enum class Job { Idle, Joint, Diagnostics, Ping, Sync };

  void start(uint32_t now, bool synced) {
    // Per 50 ms cycle: ping or sync at 12, joints at 25.
    // Start the long diagnostics frame shortly after a joint frame at 975 ms.
    constexpr uint32_t cycle = MicroRosConfig::ENCODER.publishMs;
    joint_ = now + cycle / 2;
    diag_ = now + DIAG_MS - cycle / 2 + 7;
    ping_ = now + PING_MS - 2 * cycle + cycle / 4;
    sync_ = now + SYNC_MS - 4 * cycle + cycle / 4;
    retrying_ = !synced;
    retry_ = now + RETRY_MS + cycle / 4;
  }

  Job take(uint32_t now) {
    if (due(now, ping_, PING_MS)) return Job::Ping;
    // A retry must not permanently move periodic sync onto another topic.
    if (due(now, sync_, SYNC_MS) || (retrying_ && due(now, retry_, RETRY_MS))) {
      retrying_ = false;
      return Job::Sync;
    }
    if (due(now, joint_, MicroRosConfig::ENCODER.publishMs)) return Job::Joint;
    if (due(now, diag_, DIAG_MS)) return Job::Diagnostics;
    return Job::Idle;
  }

  void retrySync(uint32_t now) {
    retrying_ = true;
    retry_ = now + RETRY_MS;
  }

 private:
  static constexpr uint32_t PING_MS = 500, SYNC_MS = 5000, RETRY_MS = 100, DIAG_MS = 1000;
  static_assert(MicroRosConfig::ENCODER.publishMs > 0);

  static bool due(uint32_t now, uint32_t &deadline, uint32_t period) {
    const uint32_t late = now - deadline;
    if (late > INT32_MAX) return false;
    deadline += (late / period + 1) * period;
    // If the next slot is imminent, skip it instead of sending a burst.
    if (deadline - now < period / 2) deadline += period;
    return true;
  }
  uint32_t joint_{}, diag_{}, ping_{}, sync_{}, retry_{};
  bool retrying_ = false;
};

// Only count actual rcl_publish attempts. Skipped samples and other topics
// must neither trip nor clear a broken publisher's consecutive error streak.
struct PublishHealth {
  uint8_t limit = 3;  // Consecutive errors that mean the session is broken.
  uint32_t errors = 0;
  uint8_t consecutive = 0;

  bool record(bool success) {
    if (success) {
      consecutive = 0;
      return true;
    }
    ++errors;
    return ++consecutive < limit;
  }
};

// Agent epoch minus the local clock. rmw_uros_sync_session() clears its own
// "synchronized" flag on every miss although the last offset is still right, so
// trusting that flag drops IMU, encoders and the web drive permission together.
// Keep stamping from the last good offset instead: 30 s at 50 ppm is 1.5 ms.
class ClockSync {
 public:
  static constexpr int64_t HOLD_NS = 30000000000LL;

  // An offset belongs to one Agent session.
  void reset() { valid_ = false; }

  bool record(bool success, int64_t epochNs, int64_t localNs) {
    if (!success || epochNs <= 0) {
      ++errors;
      return false;
    }
    offset_ = epochNs - localNs;
    syncedAt_ = localNs;
    return valid_ = true;
  }
  bool usable(int64_t localNs) const { return valid_ && localNs - syncedAt_ < HOLD_NS; }
  int64_t epoch(int64_t localNs) const { return localNs + offset_; }
  int64_t ageMs(int64_t localNs) const { return valid_ ? (localNs - syncedAt_) / 1000000 : -1; }

  uint32_t errors = 0;  // Missed replies since boot; a held offset does not hide them.

 private:
  int64_t offset_ = 0, syncedAt_ = 0;
  bool valid_ = false;
};

}  // namespace MicroRos
