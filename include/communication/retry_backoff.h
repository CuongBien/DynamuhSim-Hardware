#pragma once
#include <cstdint>

namespace Communication {
class RetryBackoff {
 public:
  constexpr RetryBackoff(uint32_t minimum, uint32_t maximum) : minimum_(minimum), maximum_(maximum), next_(minimum) {}
  uint32_t failed() {
    const uint32_t delay = next_;
    next_ = next_ >= maximum_ / 2 ? maximum_ : next_ * 2;
    return delay;
  }
  void recovered() { next_ = minimum_; }
 private:
  uint32_t minimum_, maximum_, next_;
};
}
