#include <Arduino.h>
#include <cctype>
#include <cstring>
#include "config/settings.h"
#include "drivers/motor_driver.h"
#include "encoder_test.h"

namespace {
constexpr uint8_t FAST_PERCENT = 70;
constexpr uint8_t SLOW_PERCENT = 35;
constexpr uint32_t STEP_MS = 2000;
constexpr int16_t LOGICAL_DIRECTION = 1; // Fixed for the entire test; respects per-wheel inversion.
constexpr uint8_t CAL_PERCENT = 35; // Low-duty starting point; adjust only if needed to start the raised wheel.
constexpr uint32_t CAL_MS = 500;
static_assert(CAL_PERCENT > 0 && CAL_PERCENT <= 100 && CAL_MS > 0 && CAL_MS <= 500);
static_assert(FAST_PERCENT <= 100 && SLOW_PERCENT <= FAST_PERCENT);
static_assert(STEP_MS > 0 && STEP_MS < 0x80000000UL);
static_assert(LOGICAL_DIRECTION == 1 || LOGICAL_DIRECTION == -1);

constexpr Core::Wheel ORDER[] = {Core::Wheel::FR, Core::Wheel::RR, Core::Wheel::FL, Core::Wheel::RL};
struct Step { const char *name; uint8_t percent; uint32_t duration; };
constexpr Step STEPS[] = {
    {"FAST", FAST_PERCENT, STEP_MS}, {"SLOW", SLOW_PERCENT, STEP_MS},
    {"STOP", 0, STEP_MS}, {"FAST", FAST_PERCENT, STEP_MS}, {"STOP", 0, STEP_MS},
};
constexpr size_t STEP_COUNT = sizeof(STEPS) / sizeof(STEPS[0]);
Drivers::MotorDriver motors[Core::WHEEL_COUNT] = {
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[0]}, Drivers::MotorDriver{Config::MOTOR_CONFIGS[1]},
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[2]}, Drivers::MotorDriver{Config::MOTOR_CONFIGS[3]},
};
bool initialized = false, running = false, fault = false;
bool calibrating = false;
bool encoderMode = false;
EncoderTest::Snapshot phaseStart;
size_t wheelPosition = 0, stepPosition = 0;
uint32_t stepStarted = 0;
char line[12] = {};
size_t lineSize = 0;
bool lineOverflow = false, startBlocked = false;
bool discardBufferedStarts = false;

void stopAll() { for (auto &motor : motors) motor.stop(); }
void waiting() {
  if (encoderMode) Serial.println("ENCODER MODE: motors stopped; START blocked; ZERO to reset, MOTOR to exit");
  else Serial.println("WAITING START (START; CAL FL/FR/RL/RR for one + pulse; ENCODER for manual check; STOP or ! to abort)");
}
void abortTest(const char *reason) {
  stopAll(); // Disable EN before logging or touching the input parser.
  running = false;
  calibrating = false;
  discardBufferedStarts = true;
  Serial.printf("ABORTED reason=%s; all PWM=0\n", reason);
  waiting();
}
void applyStep() {
  stopAll(); // Includes the previous wheel; never overlap two active outputs.
  const size_t index = Core::wheelIndex(ORDER[wheelPosition]);
  const auto &config = Config::MOTOR_CONFIGS[index];
  const Step &step = STEPS[stepPosition];
  phaseStart = EncoderTest::snapshot(index);
  const int16_t pwm = LOGICAL_DIRECTION * step.percent * Config::MAX_PWM / 100;
  motors[index].setSpeed(pwm);
  stepStarted = millis();
  Serial.printf("MOTOR=%s EN=%u IN1=%u IN2=%u invert=%s logical_direction=%d state=%s duty=%u%% pwm=%d/%d applied=%d duration_ms=%lu\n",
                Core::wheelName(config.wheel), config.pins.pwm, config.pins.in1, config.pins.in2,
                config.invertDirection ? "true" : "false", LOGICAL_DIRECTION, step.name,
                step.percent, pwm, Config::MAX_PWM, motors[index].getAppliedSpeed(),
                static_cast<unsigned long>(step.duration));
}
void command(bool mayStart) {
  if (std::strcmp(line, "STOP") == 0) abortTest("Serial STOP");
  else if (std::strcmp(line, "ENCODER") == 0) {
    encoderMode = true;
    abortTest("enter ENCODER mode");
    if constexpr (!EncoderTestConfig::ENABLED) EncoderTest::disabled();
  } else if (std::strcmp(line, "MOTOR") == 0) {
    encoderMode = false;
    abortTest("return to MOTOR mode; fresh START required");
  } else if (std::strcmp(line, "ZERO") == 0) {
    if (running) Serial.println("ZERO REJECTED: STOP motor sequence first");
    else EncoderTest::zero();
  }
  else if (std::strncmp(line, "CAL ", 4) == 0) {
    if (encoderMode) Serial.println("CAL REJECTED: ENCODER mode keeps all motors stopped; send MOTOR first");
    else if (!mayStart || startBlocked || running) Serial.println("CAL IGNORED (busy or aborted batch; no queue)");
    else if (!initialized || fault) Serial.println("CAL REJECTED (output fault; reset required)");
    else {
      size_t selected = Core::WHEEL_COUNT;
      for (size_t i = 0; i < Core::WHEEL_COUNT; ++i)
        if (std::strcmp(line + 4, Core::wheelName(ORDER[i])) == 0) selected = i;
      if (selected == Core::WHEEL_COUNT) { Serial.println("CAL requires FL, FR, RL or RR"); return; }
      stopAll();
      wheelPosition = selected;
      calibrating = running = true;
      const auto index = Core::wheelIndex(ORDER[wheelPosition]);
      const auto &config = Config::MOTOR_CONFIGS[index];
      const int16_t pwm = CAL_PERCENT * Config::MAX_PWM / 100;
      motors[index].setSpeed(pwm); // Logical +; invert is applied once by the driver.
      stepStarted = millis();
      Serial.printf("CAL wheel=%s EN=%u IN1=%u IN2=%u logical_sign=+1 invert=%s duty=%u%% PWM=%d applied=%d duration_ms=%lu\n",
                    Core::wheelName(config.wheel), config.pins.pwm, config.pins.in1, config.pins.in2,
                    config.invertDirection ? "true" : "false", CAL_PERCENT, pwm,
                    motors[index].getAppliedSpeed(), static_cast<unsigned long>(CAL_MS));
    }
  }
  else if (std::strcmp(line, "START") == 0) {
    if (encoderMode) Serial.println("START REJECTED: ENCODER mode keeps all motors stopped; send MOTOR first");
    else if (!mayStart || startBlocked || running) Serial.println("START IGNORED (test was/is running; no queue)");
    else if (!initialized || fault) Serial.println("START REJECTED (motor initialization/output fault; reset required)");
    else {
      wheelPosition = stepPosition = 0;
      running = true;
      Serial.println("TEST START FR -> RR -> FL -> RL; PWM duty only, no RPM measurement");
      applyStep();
    }
  } else Serial.println("UNKNOWN COMMAND (use START, CAL FL/FR/RL/RR, STOP, !, ENCODER, ZERO or MOTOR)");
}
void readSerial() {
  // Bound each RX batch so a flood cannot starve timers or the system watchdog.
  // START already buffered during a running sequence cannot restart it after !.
  bool mayStart = !running && !discardBufferedStarts;
  for (unsigned count = 0; count < 64 && Serial.available(); ++count) {
    const char c = static_cast<char>(Serial.read());
    if (c == '!') {
      abortTest("Serial !");
      mayStart = false;
      lineSize = 0; lineOverflow = false;
    } else if (c == '\n' || c == '\r') {
      if (lineOverflow) Serial.println("COMMAND TOO LONG (discarded)");
      else if (lineSize) {
        line[lineSize] = '\0';
        command(mayStart);
        if (running || discardBufferedStarts) mayStart = false;
      }
      lineSize = 0; lineOverflow = false;
    } else if (!lineOverflow) {
      if (lineSize == 0) startBlocked = running || !mayStart;
      if (lineSize < sizeof(line) - 1)
        line[lineSize++] = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
      else lineOverflow = true;
    }
  }
  if (!Serial.available()) discardBufferedStarts = false;
}
bool exclusiveOutput() {
  unsigned active = 0;
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    if (motors[i].getCommandedSpeed() != 0 || motors[i].getAppliedSpeed() != 0) {
      if (!running || i != Core::wheelIndex(ORDER[wheelPosition])) return false;
      ++active;
    }
  }
  return active <= 1;
}
}

void setup() {
  // First disable every EN before configuring directions, Serial or PWM peripherals.
  for (const auto &pins : Config::MOTOR_PINS) {
    pinMode(pins.pwm, OUTPUT);
    digitalWrite(pins.pwm, LOW);
  }
  Serial.begin(Config::SERIAL_BAUD);
  initialized = true;
  for (auto &motor : motors) if (!motor.begin()) initialized = false;
  stopAll();
  Serial.println("BOOT STOPPED; all PWM=0; standalone motor-sequence firmware");
  Serial.println("Verify supply, common GND, raised wheels and emergency power switch BEFORE START.");
  Serial.println("This local test drives motors ONLY after START or CAL; no automatic motion.");
  if (!initialized) Serial.println("FAULT STOPPED: PWM initialization failed; START disabled until reset");
  EncoderTest::begin();
  waiting();
}
void loop() {
  readSerial(); // STOP/! takes precedence over advancing the sequence.
  if (running && calibrating && uint32_t(millis() - stepStarted) >= CAL_MS) {
    stopAll();
    running = calibrating = false;
    discardBufferedStarts = Serial.available() != 0;
    Serial.println("CAL COMPLETE; all PWM=0; fresh CAL/START required");
    waiting();
  } else if (running && !calibrating && uint32_t(millis() - stepStarted) >= STEPS[stepPosition].duration) {
    stopAll();
    EncoderTest::logPhase(ORDER[wheelPosition], STEPS[stepPosition].name,
                         STEPS[stepPosition].percent != 0, phaseStart);
    if (++stepPosition == STEP_COUNT) {
      stepPosition = 0;
      if (++wheelPosition == Core::WHEEL_COUNT) {
        running = false;
        discardBufferedStarts = Serial.available() != 0;
        Serial.println("TEST COMPLETE; all PWM=0; no automatic repeat");
        waiting();
      }
    }
    if (running) applyStep();
  }
  for (auto &motor : motors) motor.update();
  if (!exclusiveOutput()) {
    fault = true;
    abortTest("output exclusivity fault");
  }
  EncoderTest::logPeriodic(encoderMode, running,
                          running ? ORDER[wheelPosition] : Core::Wheel::FL,
                          running ? (calibrating ? "CAL" : STEPS[stepPosition].name) : "IDLE");
  delay(1); // Yield to system/watchdog tasks; no multi-second blocking delay.
}
