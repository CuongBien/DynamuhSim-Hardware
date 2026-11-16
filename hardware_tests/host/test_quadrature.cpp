#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "../quadrature.h"

int main() {
  EncoderTest::Quadrature value;
  for (uint8_t before = 0; before < 4; ++before) {
    for (uint8_t after = 0; after < 4; ++after) {
      value.reset(before); value.edge(after);
      const uint8_t changed = before ^ after;
      assert(value.ab == after);
      if (!changed) assert(value.count == 0 && value.valid == 0 && value.invalid == 0);
      else if (changed == 3) assert(value.count == 0 && value.valid == 0 && value.invalid == 1);
      else assert((value.count == 1 || value.count == -1) && value.valid == 1 && value.invalid == 0);
    }
  }
  value.reset(0);
  for (uint8_t next : {1,3,2,0}) value.edge(next);
  assert(value.count == 4 && value.valid == 4 && value.invalid == 0);
  for (uint8_t next : {2,3,1,0}) value.edge(next);
  assert(value.count == 0 && value.valid == 8 && value.invalid == 0);
  value.edge(3); value.edge(3); value.edge(2);
  assert(value.count == 1 && value.valid == 9 && value.invalid == 1);
  value.reset(2); value.edge(3);
  assert(value.count == -1 && value.valid == 1 && value.invalid == 0);
  std::puts("PASS: all 16 A/B transitions, forward/reverse x4, repeated/invalid states, reset at current A/B");
}
