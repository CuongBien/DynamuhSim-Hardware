#include <Arduino.h>
#include <array>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <algorithm>
#include "config/settings.h"

FakeSerial Serial;
static std::array<uint32_t, 64> output{};
static uint32_t clockMs = 0;
static std::array<int8_t, 64> modes{}, input{};
struct Interrupt { void (*handler)(void *) = nullptr; void *context = nullptr; };
static std::array<Interrupt, 64> interrupts{};
static unsigned attachCalls = 0, readCalls = 0;
static int criticalDepth = 0;
void portENTER_CRITICAL(portMUX_TYPE *) { ++criticalDepth; }
void portEXIT_CRITICAL(portMUX_TYPE *) { assert(criticalDepth > 0); --criticalDepth; }
void portENTER_CRITICAL_ISR(portMUX_TYPE *mux) { portENTER_CRITICAL(mux); }
void portEXIT_CRITICAL_ISR(portMUX_TYPE *mux) { portEXIT_CRITICAL(mux); }
void pinMode(uint8_t pin, uint8_t mode) { modes[pin] = mode; }
int digitalRead(uint8_t pin) {
  assert(criticalDepth > 0 && modes[pin] == INPUT);
  ++readCalls; return input[pin];
}
void attachInterruptArg(uint8_t pin, void (*handler)(void *), void *context, int mode) {
  assert(mode == CHANGE && modes[pin] == INPUT);
  ++attachCalls; interrupts[pin] = {handler, context};
}
void digitalWrite(uint8_t, uint8_t) {}
bool ledcAttachChannel(uint8_t, uint32_t, uint8_t, uint8_t) { return true; }
bool ledcWrite(uint8_t pin, uint32_t duty) {
  output.at(pin) = duty;
  // Verify every intermediate PWM write, not just end-of-loop snapshots.
  assert(std::count_if(output.begin(), output.end(), [](uint32_t x) { return x != 0; }) <= 1);
  return true;
}
uint32_t millis() { return clockMs; }
void delay(uint32_t ms) { assert(ms <= 1); clockMs += ms; }
void FakeSerial::begin(unsigned baud) { assert(baud == Config::SERIAL_BAUD); }
int FakeSerial::printf(const char *format, ...) {
  char text[512]; va_list args;
  va_start(args, format); const int result = std::vsnprintf(text, sizeof(text), format, args); va_end(args);
  assert(result >= 0 && result < static_cast<int>(sizeof(text)));
  log += text; return result;
}

// Run the actual isolated sketch's setup/loop; do not link firmware main.cpp.
#include "../motor_sequence.cpp"

static void expect(uint8_t pin, unsigned duty) {
  for (uint8_t p : {12,13,14,15}) assert(output[p] == (p == pin ? duty : 0));
}
static void send(const std::string &message) { Serial.feed(message); loop(); }
static void edge(Core::Wheel wheel, uint8_t ab) {
  const auto pins = EncoderTestConfig::PINS[Core::wheelIndex(wheel)];
  input[pins.a] = ab >> 1; input[pins.b] = ab & 1;
  const auto interrupt = interrupts[pins.a];
  assert(interrupt.handler); interrupt.handler(interrupt.context);
  assert(criticalDepth == 0);
}
static void cycle(Core::Wheel wheel) { for (uint8_t ab : {1,3,2,0}) edge(wheel,ab); }
int main() {
  modes.fill(-1);
  setup(); expect(0,0);
  assert(attachCalls == (EncoderTestConfig::ENABLED ? 8 : 0));
  assert(Serial.log.find("BOOT STOPPED") != std::string::npos);
  loop(); expect(0,0);
  send("START\r\n"); expect(12,178);
  const uint32_t firstStart = stepStarted;
  send("START\n"); expect(12,178); assert(stepStarted == firstStart);
  assert(Serial.log.find("START IGNORED") != std::string::npos);
  const unsigned expectedDuties[] = {178,89,0,178,0};
  for (uint8_t pin : {12,13,14,15}) {
    for (unsigned duty : expectedDuties) {
      expect(pin,duty);
      clockMs = stepStarted + 1999; loop(); expect(pin,duty);
      loop(); // Exactly 2000 ms at entry: advance once.
    }
  }
  expect(0,0); assert(!running);
  assert(Serial.log.find("TEST COMPLETE") != std::string::npos);
  for (unsigned n = 0; n < 10; ++n) { clockMs += 2000; loop(); expect(0,0); }
  send("START\n"); expect(12,178);
  send("!"); expect(0,0); assert(!running); // No newline needed.
  send("START\n"); expect(12,178);
  send("STOP\nSTART\n"); expect(0,0); assert(!running); // No queued restart.
  send("START\n"); expect(12,178);
  send("!" + std::string(100, '\n') + "START\n");
  while (Serial.available()) loop();
  expect(0,0); assert(!running); // START across multiple RX batches is discarded.
  clockMs = UINT32_MAX - 1000;
  send("start\n"); expect(12,178);
  clockMs = stepStarted + 2000; loop(); expect(12,89); // millis rollover.
  send("STOP\r\n"); expect(0,0);
  send(std::string(30, 'S') + "\n"); expect(0,0);
  assert(Serial.log.find("COMMAND TOO LONG") != std::string::npos);
  assert(Serial.log.find("ABORTED") != std::string::npos);
  send("START\n"); expect(12,178);
  send("ENCODER\n"); expect(0,0); assert(encoderMode && !running);
  send("START\n"); expect(0,0); assert(!running);
  if constexpr (EncoderTestConfig::ENABLED) {
    cycle(Core::Wheel::FR);
    for (uint8_t ab : {2,3,1,0}) edge(Core::Wheel::RR,ab);
    edge(Core::Wheel::FL,3); edge(Core::Wheel::FL,3); edge(Core::Wheel::FL,2);
    assert(EncoderTest::snapshot(Core::wheelIndex(Core::Wheel::FR)).count == 4);
    assert(EncoderTest::snapshot(Core::wheelIndex(Core::Wheel::RR)).count == -4);
    const auto fl = EncoderTest::snapshot(Core::wheelIndex(Core::Wheel::FL));
    assert(fl.count == 1 && fl.valid == 1 && fl.invalid == 1);
    clockMs += 500; loop();
    assert(Serial.log.find("signed_count=4 delta_count=4 valid_transitions=4") != std::string::npos);
    assert(Serial.log.find("signed_count=-4 delta_count=-4") != std::string::npos);
    assert(Serial.log.find("RPM=N/A") != std::string::npos);
    cycle(Core::Wheel::FR); clockMs += 500; loop();
    assert(Serial.log.find("signed_count=8 delta_count=4 valid_transitions=8") != std::string::npos);
    send("ZERO\n");
    const auto reset = EncoderTest::snapshot(Core::wheelIndex(Core::Wheel::FL));
    assert(reset.count == 0 && reset.valid == 0 && reset.invalid == 0 && reset.ab == 2);
    edge(Core::Wheel::FL,3);
    assert(EncoderTest::snapshot(Core::wheelIndex(Core::Wheel::FL)).count == -1);
  } else {
    send("ZERO\n");
    assert(Serial.log.find("ENCODER DISABLED") != std::string::npos);
    assert(attachCalls == 0 && readCalls == 0);
    for (const auto &pin : EncoderTestConfig::PINS) assert(modes[pin.a] == -1 && modes[pin.b] == -1);
  }
  send("!START\n"); expect(0,0); assert(encoderMode && !running);
  send("MOTOR\nSTART\n"); expect(0,0); assert(!encoderMode && !running);
  send("START\n"); expect(12,178);
  if constexpr (EncoderTestConfig::ENABLED) {
    cycle(Core::Wheel::FR);
    send("ZERO\n");
    assert(Serial.log.find("ZERO REJECTED") != std::string::npos);
    Serial.log.clear();
    clockMs = stepStarted + 2000; loop(); // FAST had real valid edges.
    assert(Serial.log.find("phase=FAST delta_count=4 valid_delta=4") != std::string::npos);
    assert(Serial.log.find("NO_ENCODER_PULSES") == std::string::npos);
    Serial.log.clear(); clockMs = stepStarted + 2000; loop(); // SLOW, no edges.
    assert(Serial.log.find("NO_ENCODER_PULSES: kiểm tra dây, nguồn, GPIO và encoder") != std::string::npos);
    cycle(Core::Wheel::FR); Serial.log.clear(); clockMs = stepStarted + 2000; loop();
    assert(Serial.log.find("phase=STOP delta_count=4 valid_delta=4") != std::string::npos);
    assert(Serial.log.find("NO_ENCODER_PULSES") == std::string::npos); // Coasting allowed.
  }
  send("!\n"); expect(0,0);
  // Exercise the actual finite single-wheel calibration sketch, including
  // physical identity, no queued runs, ENCODER interlock and emergency abort.
  for (const auto wheel : {Core::Wheel::FL,Core::Wheel::FR,Core::Wheel::RL,Core::Wheel::RR}) {
    const auto index = Core::wheelIndex(wheel);
    const auto pins = Config::MOTOR_CONFIGS[index].pins;
    send(std::string("CAL ") + Core::wheelName(wheel) + "\n");
    expect(pins.pwm, CAL_PERCENT * 255 / 100);
    assert(running && calibrating);
    const uint32_t began = stepStarted;
    send("CAL FR\nSTART\n"); assert(stepStarted == began);
    clockMs = began + CAL_MS - 1; loop(); expect(pins.pwm, CAL_PERCENT * 255 / 100);
    clockMs = began + CAL_MS; loop(); expect(0,0); assert(!running && !calibrating);
    clockMs += 1000; loop(); expect(0,0);
  }
  assert(Serial.log.find("logical_sign=+1 invert=") != std::string::npos);
  assert(Serial.log.find("CAL COMPLETE") != std::string::npos);
  send("CAL FL\n"); send("STOP\nCAL RR\n"); expect(0,0); assert(!running);
  send("CAL RL\n"); send("!CAL FR\n"); expect(0,0); assert(!running);
  send("CAL XX\n"); expect(0,0);
  send("ENCODER\n"); send("CAL FR\n"); expect(0,0); assert(!running);
  send("MOTOR\n");
  clockMs = UINT32_MAX - 200;
  send("CAL RR\n"); clockMs = stepStarted + CAL_MS; loop(); expect(0,0); assert(!running);
  assert(criticalDepth == 0);
  std::puts("PASS: boot STOP, FR/RR/FL/RL sequence, all 20 timed steps, exclusive PWM writes, START ignored while busy, STOP/! abort, no queued restart, no auto-repeat, millis rollover");
  std::puts("PASS: encoder disabled causes no GPIO/ISR access; manual mode blocks START; ZERO; x4 ISR counters; phase/log deltas; RPM N/A; pulse absence and STOP coasting");
}
