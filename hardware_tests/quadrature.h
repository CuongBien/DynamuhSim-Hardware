#pragma once
#include <cstdint>

namespace EncoderTest {
// x4: each one-bit A/B edge counts. Positive: 00->01->11->10->00.
// Opposite order is negative. No motor-command direction is consulted.
struct Quadrature {
  int64_t count = 0;
  uint64_t valid = 0, invalid = 0;
  uint8_t ab = 0;
  void reset(uint8_t levels) { count = 0; valid = invalid = 0; ab = levels & 3; }
  __attribute__((always_inline)) inline void edge(uint8_t next) {
    next &= 3;
    const uint8_t changed = ab ^ next;
    if (!changed) return; // Repeated state: neither a count nor an error.
    if (changed == 3) ++invalid; // Both bits changed: do not invent direction.
    else {
      count += ((ab >> 1) ^ (next & 1)) ? 1 : -1;
      ++valid;
    }
    ab = next; // Resynchronize even after an invalid transition.
  }
};
}
