#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <atomic>
#include "config/network.h"
#include "communication/command_lease.h"
#include "communication/retry_backoff.h"
#include "communication/wifi_client.h"

namespace Communication {
class DeviceClient {
 public:
  explicit DeviceClient(Callbacks callbacks) : callbacks_(callbacks) {}
  bool begin();
  void update(); // Run only in the network task; HTTP never runs in motor/IMU tasks.
  bool ready() const { return backendReady_.load() && wifi_.connected(); }
  uint32_t generation() const { return generation_.load(); }
 private:
  static void wifiLost(void *context);
  void invalidate(const char *reason);
  void newSession();
  bool poll();
  bool sendTelemetry();
  bool request(const String &path, const String *payload, String &response);
  void logResult(const String &validation, bool accepted, bool transition = false);
  Callbacks callbacks_;
  WifiClient wifi_;
  CommandLease lease_;
  std::atomic<bool> backendReady_{false};
  std::atomic<uint32_t> generation_{0};
  uint32_t seenGeneration_ = UINT32_MAX;
  // Sole owner: network task, one request at a time; lifetime outlives HTTPClient.
  WiFiClient transport_;
  HTTPClient http_;
  RetryBackoff backoff_{NetworkConfig::BACKEND_RETRY_MS, NetworkConfig::BACKEND_MAX_RETRY_MS};
  struct Diagnostic {
    String url;
    int code = 0, length = -1, serverMs = -1;
    size_t received = 0;
    uint32_t duration = 0, ttl = 0, expiresAt = 0;
    int32_t remaining = 0;
    uint64_t seq = 0;
    bool telemetry = false;
    bool commandKnown = false;
    Core::Motion motion = Core::Motion::STOP;
  } diagnostic_;
  bool commandLogged_ = false;
  Core::Motion lastLoggedMotion_ = Core::Motion::STOP;
  int lastLoggedSpeed_ = 0;
  String session_, baseUrl_;
  uint64_t telemetrySeq_ = 0;
  uint32_t lastPoll_ = 0, lastTelemetry_ = 0, nextAttempt_ = 0;
  uint32_t lastDiagnostic_[4] = {}, suppressed_[4] = {};
  bool diagnosticLogged_[4] = {};
  uint32_t lastHandshakeLog_ = 0;
  bool handshakeLogged_ = false;
};
}
