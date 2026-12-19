#pragma once
#include "Arduino.h"
#include <array>
#include <cassert>
#include <cstddef>
class TwoWire {
 public:
  bool canBegin = true, canEnd = true;
  bool partialBeginFailure = false;
  unsigned beginCalls = 0, endCalls = 0;
  bool identityByteAvailable = true;
  std::array<uint8_t, 2> probeCodes{{2, 0}};
  // An address-only probe and a register transfer use different ESP-IDF APIs.
  // A device missing on both transactions is the default when probeCodes is 2.
  std::array<int, 2> directIds{{-1, -1}};
  std::array<unsigned, 2> directReads{}, bankWrites{};
  unsigned unexpectedAddresses = 0;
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
    if (value != 0x68 && value != 0x69) ++unexpectedAddresses;
  }
  size_t write(uint8_t byte) {
    assert(queued < tx.size());
    tx[queued++] = byte;
    return 1;
  }
  uint8_t endTransmission(bool sendStop = true) {
    if (address != 0x68 && address != 0x69) return 2;
    const size_t index = address - 0x68;
    if (!queued) {
      selected[index] = false;
      return probeCodes[index];
    }
    if (sendStop) {
      assert(queued == 2 && tx[0] == 0x7F && tx[1] == 0);
      ++bankWrites[index];
      selected[index] = bankCodes[index] == 0;
      return bankCodes[index];
    }
    assert(queued == 1 && tx[0] == 0);
    return pointerCodes[index];
  }
  size_t requestFrom(uint8_t target, size_t n, bool stop = true) {
    assert(target == address && n == 1 && stop);
    const size_t index = address - 0x68;
    if (!selected[index]) ++directReads[index];
    rx = selected[index] ? identities[index] : directIds[index];
    const size_t reported = rx < 0 ? 0 : n;
    remaining = identityByteAvailable ? reported : 0;
    return reported;
  }
  int available() { return int(remaining); }
  int read() {
    if (!remaining) return -1;
    --remaining;
    return rx;
  }
 private:
  bool initialized = false;
  std::array<bool, 2> selected{};
  std::array<uint8_t, 2> tx{};
  int rx = -1;
  uint8_t address = 0;
  size_t queued = 0;
  size_t remaining = 0;
};
extern TwoWire Wire;
