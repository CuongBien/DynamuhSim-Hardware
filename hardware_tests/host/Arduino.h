#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

constexpr uint8_t LOW = 0, HIGH = 1, OUTPUT = 1;
constexpr uint8_t INPUT = 0, CHANGE = 3;
#define ARDUINO_ISR_ATTR
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
void portENTER_CRITICAL(portMUX_TYPE *);
void portEXIT_CRITICAL(portMUX_TYPE *);
void portENTER_CRITICAL_ISR(portMUX_TYPE *);
void portEXIT_CRITICAL_ISR(portMUX_TYPE *);
void pinMode(uint8_t, uint8_t);
int digitalRead(uint8_t);
void digitalWrite(uint8_t, uint8_t);
void attachInterruptArg(uint8_t, void (*)(void *), void *, int);
bool ledcAttachChannel(uint8_t, uint32_t, uint8_t, uint8_t);
bool ledcWrite(uint8_t, uint32_t);
uint32_t millis();
void delay(uint32_t);
struct FakeSerial {
  std::deque<char> rx;
  std::string log;
  void begin(unsigned baud);
  int available() const { return static_cast<int>(rx.size()); }
  int read() { const char c = rx.front(); rx.pop_front(); return c; }
  void println(const char *message) { log += std::string(message) + '\n'; }
  int printf(const char *format, ...);
  void feed(const std::string &text) { for (char c : text) rx.push_back(c); }
};
extern FakeSerial Serial;
