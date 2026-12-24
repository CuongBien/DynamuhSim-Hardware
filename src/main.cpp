#include <Arduino.h>
#include <atomic>
#include <freertos/queue.h>
#include "config/settings.h"
#include "communication/device_client.h"
#include "drivers/imu_driver.h"
#include "drivers/motor_driver.h"

namespace {
Drivers::MotorDriver motors[Core::WHEEL_COUNT] = {
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[Core::wheelIndex(Core::Wheel::FL)]},
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[Core::wheelIndex(Core::Wheel::FR)]},
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[Core::wheelIndex(Core::Wheel::RL)]},
    Drivers::MotorDriver{Config::MOTOR_CONFIGS[Core::wheelIndex(Core::Wheel::RR)]},
};
Drivers::ImuDriver imu;
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
struct MotorRequest {
  Communication::AcceptedCommand command{};
  uint32_t generation = 0;
};
MotorRequest requested;
Communication::RobotSnapshot telemetry;
const char *stopReason = "Backend not connected";
bool motorTaskReady = false;
struct MotorDiagnostic {
  Core::Motion command = Core::Motion::STOP;
  uint64_t seq = 0;
  uint32_t at = 0;
  int32_t remaining = 0;
  bool armed = Config::MOTOR_OUTPUT_ENABLED;
  Core::WheelSpeeds requested{}, applied{};
  const char *reason = "Boot STOP";
};
QueueHandle_t motorLogs = nullptr;
std::atomic<uint32_t> lostMotorLogs{0};

// Only the Arduino loop prints these records. The motor task never waits for
// Serial, HTTP or I2C. Preserve MOVE/STOP transitions even within a 5-s log window.
void drainMotorLogs() {
  const uint32_t lost = lostMotorLogs.exchange(0);
  if (lost) Serial.printf("[CONTROL][WARN] diagnostic_queue_overflow lost=%lu; safety task did not wait\n",
                          static_cast<unsigned long>(lost));
  MotorDiagnostic event;
  for (unsigned n = 0; motorLogs && n < 8 && xQueueReceive(motorLogs, &event, 0) == pdTRUE; ++n) {
    Serial.printf("[CONTROL][INFO] at_ms=%lu command=%s seq=%llu remaining_ms=%ld armed=%s arm_reason=%s requested_pwm=%d,%d,%d,%d applied_pwm=%d,%d,%d,%d order=FL,FR,RL,RR stop_reason=%s\n",
                  static_cast<unsigned long>(event.at), Communication::motionName(event.command),
                  static_cast<unsigned long long>(event.seq), static_cast<long>(event.remaining),
                  event.armed ? "true" : "false", event.armed ? "enabled_by_config" : "hardware_verification_required",
                  event.requested[0], event.requested[1], event.requested[2], event.requested[3],
                  event.applied[0], event.applied[1], event.applied[2], event.applied[3], event.reason);
  }
}

void applyCommand(const Communication::AcceptedCommand &command, uint32_t generation) {
  portENTER_CRITICAL(&stateMux);
  requested = {command, generation};
  stopReason = nullptr;
  portEXIT_CRITICAL(&stateMux);
}
void requestStop(const char *reason) {
  portENTER_CRITICAL(&stateMux);
  requested = {};
  stopReason = reason;
  portEXIT_CRITICAL(&stateMux);
}
Communication::RobotSnapshot snapshot() {
  portENTER_CRITICAL(&stateMux);
  const auto copy = telemetry;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}
Communication::DeviceClient client({applyCommand, requestStop, snapshot});

// Sole motor writer after setup; never waits on HTTP, I2C, reconnect or Serial.
void motorTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  MotorDiagnostic previous;
  bool logged = false;
  for (;;) {
    MotorRequest req;
    const char *reason;
    portENTER_CRITICAL(&stateMux);
    req = requested;
    reason = stopReason;
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    const bool expired = int32_t(now - req.command.expiresAt) >= 0;
    const bool transportReady = client.ready() && req.generation == client.generation();
    Core::WheelSpeeds duty{};
    if (Communication::commandUsable(req.command, req.generation, client.generation(),
                                     client.ready(), Config::MOTOR_OUTPUT_ENABLED, now))
      duty = req.command.speeds;
    MotorDiagnostic event;
    event.command = req.command.motion;
    event.seq = req.command.seq;
    event.at = now;
    event.remaining = req.command.expiresAt ? int32_t(req.command.expiresAt - now) : 0;
    event.requested = req.command.speeds;
    bool moving = false;
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      motors[i].setSpeed(duty[i]);
      event.applied[i] = motors[i].getAppliedSpeed();
      moving |= event.applied[i] != 0;
    }
    event.reason = !transportReady ? (reason ? reason : "Backend disconnected") :
                   req.command.motion == Core::Motion::STOP ? "Command STOP" :
                   expired ? "Command lease expired" :
                   !Config::MOTOR_OUTPUT_ENABLED ? "Motor output disarmed" : "none";
    if (!logged || event.command != previous.command || event.requested != previous.requested ||
        event.applied != previous.applied || event.reason != previous.reason) {
      if (!motorLogs || xQueueSend(motorLogs, &event, 0) != pdTRUE) lostMotorLogs.fetch_add(1);
      previous = event;
      logged = true;
    }
    portENTER_CRITICAL(&stateMux);
    for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
      telemetry.commanded[i] = motors[i].getCommandedSpeed();
      telemetry.applied[i] = event.applied[i];
    }
    telemetry.stopReason = moving ? nullptr : event.reason;
    telemetry.state = moving ? Core::RobotState::MOVING : Core::RobotState::STOPPED;
    if (!Config::MOTOR_OUTPUT_ENABLED) telemetry.error = "Motor output disarmed: verify hardware before enabling";
    else if (!transportReady) telemetry.error = reason ? reason : "Backend disconnected";
    else if (expired && req.command.expiresAt != 0) telemetry.error = "Command lease expired";
    else telemetry.error = nullptr;
    portEXIT_CRITICAL(&stateMux);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(Config::MOTOR_CONTROL_PERIOD_MS));
  }
}
void networkTask(void *) {
  for (;;) {
    client.update();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

}

void setup() {
  // Disable all EN before configuring any driver, radio or I2C.
  for (const auto &pins : Config::MOTOR_PINS) {
    pinMode(pins.pwm, OUTPUT);
    digitalWrite(pins.pwm, LOW);
  }
  Serial.begin(Config::SERIAL_BAUD);
  bool pwmReady = true;
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    const bool ready = motors[i].begin();
    pwmReady &= ready;
    Serial.printf("[MOTOR][%s] %s %s\n", ready ? "INFO" : "ERROR",
                  Core::wheelName(Config::MOTOR_CONFIGS[i].wheel), ready ? "ready, coast" : "PWM init failed");
  }
  motorLogs = xQueueCreate(64, sizeof(MotorDiagnostic));
  if (!motorLogs) Serial.println("[CONTROL][ERROR] Diagnostic queue allocation failed; transition logs unavailable");
  if (pwmReady) motorTaskReady = xTaskCreate(motorTask, "motor-deadman", 4096, nullptr, 4, nullptr) == pdPASS;
  if (!motorTaskReady) {
    for (auto &motor : motors) motor.stop();
    telemetry.state = Core::RobotState::ERROR;
    telemetry.error = "Motor PWM/task initialization failed";
  }
  if (!Config::MOTOR_OUTPUT_ENABLED) Serial.println("[SAFETY][WARN] Motor output DISARMED; telemetry/network testing only");
  if (client.begin()) {
    if (xTaskCreate(networkTask, "ubuntu-client", 12288, nullptr, 2, nullptr) != pdPASS) {
      requestStop("Network task creation failed");
      Serial.println("[SERVER][ERROR] Network task creation failed; motors remain stopped");
    }
  }
  // Network/control are live even if sensor startup or retry takes time.
  imu.begin();
}
void loop() {
  drainMotorLogs();
  static uint32_t lastRead = 0;
  const uint32_t now = millis(), late = now - lastRead;
  if (late >= Config::IMU_SAMPLE_MS) {
    lastRead = late < 2 * Config::IMU_SAMPLE_MS ? lastRead + Config::IMU_SAMPLE_MS : now;
    imu.update();
    const auto reading = imu.snapshot();
    portENTER_CRITICAL(&stateMux);
    telemetry.imu = reading;
    portEXIT_CRITICAL(&stateMux);
  }
  delay(1);
}
