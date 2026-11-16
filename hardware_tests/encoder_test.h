#pragma once
#include <Arduino.h>
#include "encoder_config.h"
#include "quadrature.h"

namespace EncoderTest {
struct Snapshot { int64_t count = 0; uint64_t valid = 0, invalid = 0; uint8_t ab = 0; };
struct Context { uint8_t a = 0, b = 0; Quadrature decoder; };
// ISR/loop share only this state, always under mux. No Serial or allocation in ISR.
inline Context contexts[Core::WHEEL_COUNT];
inline portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
inline Snapshot previous[Core::WHEEL_COUNT];
inline uint32_t lastLogAt = 0;

__attribute__((always_inline)) inline uint8_t levels(const Context &context) {
  return (digitalRead(context.a) ? 2 : 0) | (digitalRead(context.b) ? 1 : 0);
}
inline void ARDUINO_ISR_ATTR onEdge(void *argument) {
  auto &context = *static_cast<Context *>(argument);
  portENTER_CRITICAL_ISR(&mux);
  context.decoder.edge(levels(context));
  portEXIT_CRITICAL_ISR(&mux);
}
inline Snapshot snapshot(size_t index) {
  Snapshot result;
  if constexpr (EncoderTestConfig::ENABLED) {
    portENTER_CRITICAL(&mux);
    const auto &state = contexts[index].decoder;
    result = {state.count, state.valid, state.invalid, levels(contexts[index])};
    portEXIT_CRITICAL(&mux);
  }
  return result;
}
inline void disabled() {
  Serial.println("ENCODER DISABLED: confirm module/GPIO35-37 availability and safe A/B levels, then set both DYNAMUHSIM_TEST_ENCODER_*_CONFIRMED flags in hardware_tests/encoder_config.h to 1 and rebuild; no GPIO/ISR initialized");
}
inline void zero() {
  if constexpr (!EncoderTestConfig::ENABLED) { disabled(); return; }
  portENTER_CRITICAL(&mux);
  for (auto &context : contexts) context.decoder.reset(levels(context));
  portEXIT_CRITICAL(&mux);
  // Log baselines reset too: ZERO must not produce a bogus negative delta/RPM.
  for (auto &value : previous) value = {};
  lastLogAt = millis();
  Serial.println("ENCODER ZERO: all signed/valid/invalid counters reset atomically; decode=x4");
}
inline void begin() {
  if constexpr (!EncoderTestConfig::ENABLED) { disabled(); return; }
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    auto &context = contexts[i];
    context.a = EncoderTestConfig::PINS[i].a;
    context.b = EncoderTestConfig::PINS[i].b;
    pinMode(context.a, INPUT); // Never enable internal pull-up/down implicitly.
    pinMode(context.b, INPUT);
    portENTER_CRITICAL(&mux);
    context.decoder.reset(levels(context));
    portEXIT_CRITICAL(&mux);
    attachInterruptArg(context.a, onEdge, &context, CHANGE);
    attachInterruptArg(context.b, onEdge, &context, CHANGE);
    Serial.printf("ENCODER wheel=%s A_GPIO=%u B_GPIO=%u decode=x4 input=INPUT no_internal_pull\n",
                  Core::wheelName(static_cast<Core::Wheel>(i)), context.a, context.b);
  }
  lastLogAt = millis();
}
inline void logPeriodic(bool manual, bool running, Core::Wheel active, const char *phase) {
  if constexpr (!EncoderTestConfig::ENABLED) return;
  const uint32_t now = millis(), elapsed = uint32_t(now - lastLogAt);
  if (elapsed < EncoderTestConfig::LOG_PERIOD_MS) return;
  lastLogAt = now;
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const auto wheel = static_cast<Core::Wheel>(i);
    const auto value = snapshot(i);
    const int64_t delta = value.count - previous[i].count;
    Serial.printf("ENC wheel=%s A=%u B=%u signed_count=%lld delta_count=%lld valid_transitions=%llu invalid_transitions=%llu phase=%s window_ms=%lu RPM=",
                  Core::wheelName(wheel), unsigned(value.ab >> 1), unsigned(value.ab & 1),
                  static_cast<long long>(value.count), static_cast<long long>(delta),
                  static_cast<unsigned long long>(value.valid), static_cast<unsigned long long>(value.invalid),
                  manual ? "MANUAL" : running && wheel == active ? phase : "IDLE",
                  static_cast<unsigned long>(elapsed));
    if constexpr (EncoderTestConfig::COUNTS_PER_OUTPUT_REVOLUTION == 0) Serial.println("N/A");
    else Serial.printf("%.2f\n", double(delta) * 60000.0 /
                       (double(EncoderTestConfig::COUNTS_PER_OUTPUT_REVOLUTION) * elapsed));
    previous[i] = value; // Only the log baseline changes, never the ISR count.
  }
}
inline void logPhase(Core::Wheel wheel, const char *phase, bool powered, const Snapshot &start) {
  if constexpr (!EncoderTestConfig::ENABLED) {
    Serial.printf("ENC_PHASE wheel=%s phase=%s encoder=DISABLED delta_count=N/A RPM=N/A\n",
                  Core::wheelName(wheel), phase);
    return;
  }
  const auto value = snapshot(Core::wheelIndex(wheel));
  const uint64_t valid = value.valid - start.valid;
  Serial.printf("ENC_PHASE wheel=%s phase=%s delta_count=%lld valid_delta=%llu invalid_delta=%llu\n",
                Core::wheelName(wheel), phase, static_cast<long long>(value.count - start.count),
                static_cast<unsigned long long>(valid), static_cast<unsigned long long>(value.invalid - start.invalid));
  // A zero signed delta can still contain real forward/reverse edges. Diagnose
  // absence of valid edges, not a net-zero displacement; never warn during STOP.
  if (powered && valid == 0)
    Serial.println("NO_ENCODER_PULSES: kiểm tra dây, nguồn, GPIO và encoder");
}
}
