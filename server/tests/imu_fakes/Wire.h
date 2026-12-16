#pragma once
#include "Arduino.h"
#include <array>
#include <cstddef>
class TwoWire {
 public:
  bool canBegin = true, canEnd = true;
  bool partialBeginFailure = false;
  unsigned beginCalls = 0, endCalls = 0;
  bool identityByteAvailable = true;
  std::array<uint8_t, 2> probeCodes{{2, 0}};
  std::array<int, 2> identities{{0xEA, 0xEA}};
  std::array<uint8_t, 2> bankCodes{{0, 0}};
  std::array<uint8_t, 2> pointerCodes{{0, 0}};
  bool begin(uint8_t, uint8_t, uint32_t = 0) {
    ++beginCalls;
    if (partialBeginFailure) {
      partialBeginFailure = false;
      initialized = true;
      return false;
    }
    if (initialized) return true;
    initialized = canBegin;
    return canBegin;
  }
  bool end() {
    ++endCalls;
    if (canEnd) initialized = false;
    return canEnd;
  }
  void setClock(uint32_t) {}
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t value) {
    address = value;
    queued = 0;
  }
  size_t write(uint8_t) {
    ++queued;
    return 1;
  }
  uint8_t endTransmission(bool sendStop = true) {
    if (address != 0x68 && address != 0x69) return 2;
    const size_t index = address - 0x68;
    if (!queued) return probeCodes[index];
    return sendStop ? bankCodes[index] : pointerCodes[index];
  }
  size_t requestFrom(uint8_t, size_t n, bool = true) {
    const size_t reported = identities[address - 0x68] < 0 ? 0 : n;
    remaining = identityByteAvailable ? reported : 0;
    return reported;
  }
  int available() { return int(remaining); }
  int read() {
    if (!remaining) return -1;
    --remaining;
    return identities[address - 0x68];
  }
 private:
  bool initialized = false;
  uint8_t address = 0;
  size_t queued = 0;
  size_t remaining = 0;
};
extern TwoWire Wire;
