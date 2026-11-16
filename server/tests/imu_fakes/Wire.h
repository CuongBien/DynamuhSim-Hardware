#pragma once
#include "Arduino.h"
#include <cstddef>
class TwoWire {
 public:
  bool begin(uint8_t, uint8_t) { return true; }
  void setClock(uint32_t) {}
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t value) { address=value; }
  size_t write(uint8_t) { return 1; }
  uint8_t endTransmission(bool=true) { return address==0x69 ? 0 : 2; }
  size_t requestFrom(uint8_t, size_t n, bool=true) { remaining=n; return n; }
  int available() { return int(remaining); }
  int read() { if (!remaining) return -1; --remaining; return 0xEA; }
 private:
  uint8_t address=0;
  size_t remaining=0;
};
extern TwoWire Wire;
