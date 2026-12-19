#pragma once
#include <cstdint>
struct TestSerial {
  void println(const char *) {}
  template<class... Args> void printf(const char *, Args...) {}
};
extern TestSerial Serial;
uint32_t millis();
void delay(uint32_t);

inline constexpr int INPUT_PULLUP = 0, OUTPUT = 1, LOW = 0;
inline void pinMode(int, int) {}
inline int heldLowPin = -1;
inline int digitalRead(int pin) { return pin == heldLowPin ? LOW : 1; }
inline void digitalWrite(int, int) {}
inline void delayMicroseconds(unsigned) {}
