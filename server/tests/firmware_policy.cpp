#include <cassert>
#include <iostream>
#include <limits>
#include "communication/command_lease.h"
#include "communication/http_response.h"
#include "communication/retry_backoff.h"

using namespace Communication;
const std::string SERVER = "11111111-1111-4111-8111-111111111111";
const std::string EPOCH = "22222222-2222-4222-8222-222222222222";
RemoteCommand stopFrame() { return {SERVER, EPOCH, 1, Core::Motion::STOP, 0, 0}; }

int main(int argc, char **) {
  CommandLease lease;
  if (argc > 1) {
    RemoteCommand frame;
    std::string name;
    uint32_t started, now;
    while (std::cin >> frame.serverId >> frame.epoch >> frame.seq >> name >> frame.speed >> frame.ttl >> started >> now) {
      const bool ok = parseMotion(name.c_str(), frame.motion) && lease.accept(frame, started, now);
      std::cout << ok << ' ' << lease.command().expiresAt;
      for (auto duty : lease.command().speeds) std::cout << ' ' << duty;
      std::cout << '\n';
    }
    return 0;
  }
  // All seven motions, preserved physical order and independent speed limiting.
  assert((wheelSpeeds(Core::Motion::FORWARD, 100) == Core::WheelSpeeds{255,255,255,255}));
  assert((wheelSpeeds(Core::Motion::BACKWARD, 100) == Core::WheelSpeeds{-255,-255,-255,-255}));
  assert((wheelSpeeds(Core::Motion::STRAFE_LEFT, 100) == Core::WheelSpeeds{-255,255,255,-255}));
  assert((wheelSpeeds(Core::Motion::STRAFE_RIGHT, 100) == Core::WheelSpeeds{255,-255,-255,255}));
  assert((wheelSpeeds(Core::Motion::ROTATE_LEFT, 100) == Core::WheelSpeeds{-255,255,-255,255}));
  assert((wheelSpeeds(Core::Motion::ROTATE_RIGHT, 100) == Core::WheelSpeeds{255,-255,255,-255}));
  assert((wheelSpeeds(Core::Motion::STOP, 100) == Core::WheelSpeeds{}));
  assert(wheelSpeeds(Core::Motion::FORWARD, 101)[0] == 255);
  assert(wheelSpeeds(Core::Motion::FORWARD, -1)[0] == 0);
  assert(wheelSpeeds(Core::Motion::FORWARD, 25)[0] == 63);
  // Simultaneous normalization: never independently clip and distort ratios.
  assert((normalizeWheelSpeeds({510,255,-510,-255}) == Core::WheelSpeeds{255,127,-255,-127}));
  assert((normalizeWheelSpeeds({200,100,-50,0}) == Core::WheelSpeeds{200,100,-50,0}));
  assert((normalizeWheelSpeeds({0,0,0,0}) == Core::WheelSpeeds{}));
  const auto extreme = normalizeWheelSpeeds({INT32_MIN, INT32_MAX, 0, 1});
  assert(extreme[0] == -255 && extreme[1] == 254 && extreme[2] == 0 && extreme[3] == 0);
  for (int scale : {1, 2, 3, 17, 1000}) {
    const std::array<int32_t,4> raw = {scale*300, scale*150, -scale*75, 0};
    const auto result = normalizeWheelSpeeds(raw);
    assert(result[0] == 255 && result[1] == 127 && result[2] == -63 && result[3] == 0);
    for (const auto pwm : result) assert(pwm >= -255 && pwm <= 255);
  }
  for (const auto direction : {Core::Motion::STOP, Core::Motion::FORWARD, Core::Motion::BACKWARD,
                               Core::Motion::STRAFE_LEFT, Core::Motion::STRAFE_RIGHT,
                               Core::Motion::ROTATE_LEFT, Core::Motion::ROTATE_RIGHT}) {
    const auto full = wheelSpeeds(direction, 100);
    const auto quarter = wheelSpeeds(direction, 25);
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) assert(quarter[i] == full[i] * 63 / 255);
  }
  Core::Motion motion;
  assert(!parseMotion("FLY", motion));

  auto stopped = stopFrame();
  RemoteCommand moving{SERVER, EPOCH, 2, Core::Motion::FORWARD, 25, 300};
  assert(!lease.accept(moving, 1000, 1010)); // Startup cannot jump directly into motion.
  assert(lease.accept(stopped, 1000, 1010));
  assert(lease.accept(moving, 1100, 1140));
  assert(lease.command().expiresAt == 1400); // RTT charged to lease, not now+TTL.
  assert(commandUsable(lease.command(), 1, 1, true, true, 1140));
  assert(!commandUsable(lease.command(), 1, 1, false, true, 1140)); // Wi-Fi/HTTP error.
  assert(!commandUsable(lease.command(), 1, 2, true, true, 1140)); // Late response after reconnect.
  assert(!commandUsable(lease.command(), 1, 1, true, false, 1140)); // Disarmed.
  assert(!commandUsable(lease.command(), 1, 1, true, true, 1400)); // Deadline, regardless of transport.
  assert(lease.accept(moving, 1200, 1240));
  assert(lease.command().expiresAt == 1400); // Repeated polling cannot renew seq.
  assert(!lease.accept(moving, 1400, 1410));
  assert((lease.command().speeds == Core::WheelSpeeds{}));
  assert(lease.accept(stopped, 1500, 1510));
  assert(!lease.accept(moving, 1600, 1900)); // Lease expires in transit.
  assert(lease.accept(stopped, 2000, 2010));
  moving.ttl = 401; assert(!lease.accept(moving, 2100, 2110)); moving.ttl = 300;
  assert(lease.accept(stopped, 2000, 2010));
  moving.speed = -1; assert(!lease.accept(moving, 2100, 2110)); moving.speed = 25;
  assert(lease.accept(stopped, 2000, 2010));
  assert(lease.accept(moving, 2100, 2110));
  moving.speed = 26; assert(!lease.accept(moving, 2150, 2160)); moving.speed = 25;
  assert(lease.accept(stopped, 2200, 2210));
  moving.serverId = EPOCH; assert(!lease.accept(moving, 2300, 2310)); moving.serverId = SERVER;
  assert(lease.accept(stopped, 2200, 2210));
  moving.epoch = SERVER; assert(!lease.accept(moving, 2300, 2310)); moving.epoch = EPOCH;
  assert(lease.accept(stopped, 2400, 2410));
  assert(lease.accept(moving, 2500, 2510));
  auto old = stopped; old.seq = 0; assert(!lease.accept(old, 2600, 2610));
  lease.reset(); assert(!lease.accept(moving, 2700, 2710)); // Reconnect requires STOP.
  // A transient HTTP failure keeps the device session, but clears the local lease.
  // Recovery's STOP changes the backend epoch; a pre-failure MOVE cannot resume.
  auto recovered = stopped;
  recovered.epoch = SERVER; recovered.seq = 3;
  assert(lease.accept(recovered, 2800, 2810));
  assert(!lease.accept(moving, 2820, 2830));
  assert(lease.accept(recovered, 2840, 2850));
  auto freshMove = moving;
  freshMove.epoch = recovered.epoch; freshMove.seq = 4;
  assert(lease.accept(freshMove, 2860, 2870));
  assert(commandUsable(lease.command(), 3, 3, true, true, 2870));
  assert(!commandUsable(lease.command(), 3, 3, true, true, 3360)); // HTTP can still be blocked.
  lease.reset();
  assert(lease.accept(stopped, 0, 0));
  moving.ttl = 300;
  assert(lease.accept(moving, UINT32_MAX - 100, UINT32_MAX - 50));
  assert(lease.command().expiresAt == 199);
  assert(lease.accept(moving, 10, 20)); // Same seq still uses wrapped original deadline.
  assert(lease.command().expiresAt == 199);
  assert(!lease.accept(moving, 190, 199));
  auto malformed = stopped; malformed.serverId = std::string(36, 'z');
  assert(!lease.accept(malformed, 0, 0));
  // Reproduce the former HTTP-200/200-ms false failure; valid ACKs can be slower
  // than motion TTL, but delayed movement still fails the independent lease.
  assert(httpResponseError(200, 11, 11, 350, 1500) == nullptr);
  assert(httpResponseError(200, 11, 10, 350, 1500) != nullptr);
  assert(httpResponseError(200, -1, 11, 10, 1500) != nullptr);
  assert(httpResponseError(200, 1025, 1025, 10, 1500) != nullptr);
  assert(httpResponseError(200, 11, 11, 1500, 1500) != nullptr);
  assert(httpResponseError(401, 11, 11, 10, 1500) != nullptr);
  assert(httpResponseError(-1, -1, 0, 300, 1500) != nullptr);
  assert(httpResponseError(-11, -1, 0, 500, 1500) != nullptr);
  assert(lease.accept(stopped, 1000, 1010));
  assert(!lease.accept(moving, 1020, 1370));
  RetryBackoff retry(250, 2000);
  for (uint32_t expected : {250, 500, 1000, 2000, 2000}) assert(retry.failed() == expected);
  retry.recovered(); assert(retry.failed() == 250);
  std::cout << "PASS: kinematics, PWM limits, STOP handshake, TTL/RTT, duplicate non-renewal, replay, reconnect, rollover\n";
}
