#pragma once
#include <cstdint>
struct TestSerial {
  void println(const char *) {}
  template<class... Args> void printf(const char *, Args...) {}
};
extern TestSerial Serial;
uint32_t millis();
void delay(uint32_t);
