#include "communication/command_lease.h"
#include <algorithm>
#include <cstring>
#include "config/settings.h"

namespace Communication {
namespace {
// Sole motion-to-wheel table. X roller arrangement, logical forward-positive,
// physical FL/FR/RL/RR. Electrical polarity belongs ONLY to MotorDriver.
constexpr std::array<std::array<int8_t, Core::WHEEL_COUNT>, 7> MOTION_SIGNS = {{
    { 0,  0,  0,  0}, // STOP
    { 1,  1,  1,  1}, // FORWARD
    {-1, -1, -1, -1}, // BACKWARD
    {-1,  1,  1, -1}, // STRAFE_LEFT
    { 1, -1, -1,  1}, // STRAFE_RIGHT
    {-1,  1, -1,  1}, // ROTATE_LEFT
    { 1, -1,  1, -1}, // ROTATE_RIGHT
}};
static_assert(MOTION_SIGNS.size() == static_cast<size_t>(Core::Motion::ROTATE_RIGHT) + 1,
              "Update the sole Mecanum table when motion enum changes");
bool uuidValid(const std::string &value) {
  if (value.size() != 36) return false;
  for (size_t i = 0; i < value.size(); ++i) {
    const char c = value[i];
    if (i == 8 || i == 13 || i == 18 || i == 23) { if (c != '-') return false; }
    else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
  }
  return true;
}
}
const char *motionName(Core::Motion motion) {
  switch (motion) {
    case Core::Motion::STOP: return "STOP";
    case Core::Motion::FORWARD: return "FORWARD";
    case Core::Motion::BACKWARD: return "BACKWARD";
    case Core::Motion::STRAFE_LEFT: return "STRAFE_LEFT";
    case Core::Motion::STRAFE_RIGHT: return "STRAFE_RIGHT";
    case Core::Motion::ROTATE_LEFT: return "ROTATE_LEFT";
    case Core::Motion::ROTATE_RIGHT: return "ROTATE_RIGHT";
    default: return "UNKNOWN";
  }
}
bool parseMotion(const char *text, Core::Motion &motion) {
  if (!text) return false;
  const char *names[] = {"STOP", "FORWARD", "BACKWARD", "STRAFE_LEFT", "STRAFE_RIGHT", "ROTATE_LEFT", "ROTATE_RIGHT"};
  for (unsigned i = 0; i < 7; ++i) if (std::strcmp(text, names[i]) == 0) {
    motion = static_cast<Core::Motion>(i);
    return true;
  }
  return false;
}

Core::WheelSpeeds normalizeWheelSpeeds(const std::array<int32_t, Core::WHEEL_COUNT> &mixed) {
  int64_t peak = Config::MAX_PWM;
  for (const auto speed : mixed) {
    const int64_t magnitude = speed < 0 ? -int64_t(speed) : int64_t(speed);
    peak = std::max(peak, magnitude);
  }
  Core::WheelSpeeds result{};
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i)
    result[i] = static_cast<int16_t>(int64_t(mixed[i]) * Config::MAX_PWM / peak);
  return result;
}
Core::WheelSpeeds wheelSpeeds(Core::Motion motion, int percent) {
  const size_t index = static_cast<size_t>(motion);
  if (index >= MOTION_SIGNS.size()) return {};
  const int32_t duty = std::clamp(percent, 0, 100) * Config::MAX_PWM / 100;
  std::array<int32_t, Core::WHEEL_COUNT> mixed{};
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) mixed[i] = MOTION_SIGNS[index][i] * duty;
  return normalizeWheelSpeeds(mixed);
}

bool commandUsable(const AcceptedCommand &command, uint32_t requestGeneration,
                   uint32_t currentGeneration, bool ready, bool outputsEnabled, uint32_t now) {
  return outputsEnabled && ready && requestGeneration == currentGeneration &&
         int32_t(now - command.expiresAt) < 0;
}

void CommandLease::reset() {
  synchronized_ = false;
  last_ = {};
  command_ = {};
  error_ = nullptr;
}
bool CommandLease::reject(const char *error) {
  reset();
  error_ = error;
  return false;
}
bool CommandLease::accept(const RemoteCommand &frame, uint32_t requestStarted, uint32_t now) {
  if (!uuidValid(frame.serverId) || !uuidValid(frame.epoch) || frame.speed < 0 || frame.speed > 100 ||
      frame.ttl > 400 || static_cast<unsigned>(frame.motion) > static_cast<unsigned>(Core::Motion::ROTATE_RIGHT))
    return reject("Invalid command fields");
  if (frame.motion == Core::Motion::STOP) {
    if (frame.speed != 0 || frame.ttl != 0) return reject("Invalid STOP");
    if (synchronized_ && frame.serverId == last_.serverId && frame.seq < last_.seq)
      return reject("Out-of-order STOP");
    synchronized_ = true;
    last_ = frame;
    command_ = {};
    command_.seq = frame.seq;
    return true;
  }
  if (!synchronized_ || frame.serverId != last_.serverId || frame.epoch != last_.epoch)
    return reject("STOP handshake required");
  if (frame.seq < last_.seq) return reject("Out-of-order command");
  if (frame.ttl == 0 || uint32_t(now - requestStarted) >= frame.ttl)
    return reject("Command expired in transit");
  if (frame.seq == last_.seq) {
    if (frame.motion != last_.motion || frame.speed != last_.speed)
      return reject("Sequence payload changed");
    if (int32_t(now - command_.expiresAt) >= 0) return reject("Duplicate command expired");
    // Same seq never renews the original deadline, even if peer sends a new TTL.
    return true;
  }
  last_ = frame;
  command_.speeds = wheelSpeeds(frame.motion, frame.speed);
  command_.motion = frame.motion;
  command_.seq = frame.seq;
  // Anchored at request start, conservatively charging ALL round-trip latency.
  command_.expiresAt = requestStarted + frame.ttl;
  return true;
}
}
