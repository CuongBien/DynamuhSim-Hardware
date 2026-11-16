#pragma once
#include <atomic>
#include <cstdint>

namespace Communication {
class WifiClient {
 public:
  using LostHandler = void (*)(void *);
  void begin(LostHandler onLost, void *context);
  void update();
  bool connected() const { return linkUp_.load(); }
 private:
  std::atomic<bool> linkUp_{false};
  std::atomic<bool> lostPending_{false};
  std::atomic<uint8_t> lastReason_{0};
  bool reportedConnected_ = false;
  uint32_t lastAttempt_ = 0;
  uint32_t lastErrorLog_ = 0;
  bool errorLogged_ = false;
};
}
