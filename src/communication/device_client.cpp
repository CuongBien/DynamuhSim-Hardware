#include "communication/device_client.h"
#include "communication/http_response.h"
#include <HTTPClient.h>
#include <WiFi.h>
#include <esp_system.h>
#include <cmath>
#include "config/network.h"
#include "config/settings.h"

namespace Communication {
void DeviceClient::wifiLost(void *context) {
  auto &self = *static_cast<DeviceClient *>(context);
  self.invalidate("Wi-Fi disconnected");
}
void DeviceClient::invalidate(const char *reason) {
  // Transport failure revokes motion, not the boot/session identity or telemetry sequence.
  backendReady_.store(false);
  generation_.fetch_add(1);
  callbacks_.stop(reason);
}
bool DeviceClient::begin() {
  if (!NetworkConfig::SSID[0] || strlen(NetworkConfig::TOKEN) < 32 ||
      !NetworkConfig::SERVER_HOST[0] || strpbrk(NetworkConfig::SERVER_HOST, "/@?#") || strcmp(NetworkConfig::SERVER_HOST, "127.0.0.1") == 0 ||
      strcmp(NetworkConfig::SERVER_HOST, "localhost") == 0) {
    Serial.println("[WIFI][ERROR] Configure config/network_secrets.h: SSID, LAN SERVER_HOST, device token >=32 chars");
    callbacks_.stop("Network configuration missing");
    return false;
  }
  baseUrl_ = String("http://") + NetworkConfig::SERVER_HOST + ":" + NetworkConfig::SERVER_PORT;
  Serial.printf("[SERVER][INFO] Ubuntu endpoint=%s\n", baseUrl_.c_str());
  wifi_.begin(wifiLost, this);
  return true;
}
void DeviceClient::newSession() {
  uint8_t bytes[16];
  esp_fill_random(bytes, sizeof(bytes));
  bytes[6] = (bytes[6] & 0x0f) | 0x40;
  bytes[8] = (bytes[8] & 0x3f) | 0x80;
  char uuid[37];
  snprintf(uuid, sizeof(uuid), "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
           bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
           bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);
  session_ = uuid;
  telemetrySeq_ = 0;
  lease_.reset();
  backendReady_.store(false);
}
void DeviceClient::logResult(const String &validation, bool accepted, bool transition) {
  const unsigned slot = (diagnostic_.telemetry ? 2 : 0) + (accepted ? 1 : 0);
  const uint32_t now = millis();
  if (!transition && diagnosticLogged_[slot] && uint32_t(now - lastDiagnostic_[slot]) < NetworkConfig::ERROR_LOG_MS) {
    ++suppressed_[slot];
    return;
  }
  diagnosticLogged_[slot] = true;
  lastDiagnostic_[slot] = now;
  const String error = diagnostic_.code < 0 ? HTTPClient::errorToString(diagnostic_.code) : String("none");
  Serial.printf("[SERVER][%s] %s url=%s duration_ms=%lu handler_ms=%d rssi_dbm=%ld status=%d error=%s bytes=%u/%d json=%s session=%s command=%s seq=%llu ttl_ms=%lu expiry_ms=%lu remaining_ms=%ld suppressed=%lu\n",
                accepted ? "INFO" : "WARN", diagnostic_.telemetry ? "POST" : "GET", diagnostic_.url.c_str(),
                static_cast<unsigned long>(diagnostic_.duration), diagnostic_.serverMs,
                static_cast<long>(WiFi.RSSI()), diagnostic_.code, error.c_str(),
                unsigned(diagnostic_.received), diagnostic_.length, validation.c_str(), session_.c_str(),
                diagnostic_.commandKnown ? motionName(diagnostic_.motion) : "N/A",
                static_cast<unsigned long long>(diagnostic_.seq), static_cast<unsigned long>(diagnostic_.ttl),
                static_cast<unsigned long>(diagnostic_.expiresAt),
                static_cast<long>(diagnostic_.remaining), static_cast<unsigned long>(suppressed_[slot]));
  suppressed_[slot] = 0;
}
bool DeviceClient::request(const String &path, const String *payload, String &response) {
  diagnostic_ = {};
  diagnostic_.url = baseUrl_ + path;
  diagnostic_.telemetry = payload != nullptr;
  diagnostic_.seq = payload ? telemetrySeq_ : 0;
  const uint32_t started = millis();
  http_.setConnectTimeout(NetworkConfig::HTTP_CONNECT_TIMEOUT_MS);
  http_.setTimeout(NetworkConfig::HTTP_READ_TIMEOUT_MS);
  http_.useHTTP10(false);
  http_.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
  http_.setReuse(true);
  if (!http_.begin(transport_, diagnostic_.url)) {
    diagnostic_.duration = millis() - started;
    logResult("not_parsed:http_begin_failed", false);
    return false;
  }
  const char *responseHeaders[] = {"X-Server-Duration-Ms"};
  http_.collectHeaders(responseHeaders, 1);
  http_.addHeader("Authorization", String("Bearer ") + NetworkConfig::TOKEN);
  if (payload) http_.addHeader("Content-Type", "application/json");
  // In particular, do not delay the POST body behind the preceding small headers.
  // The first GET establishes the socket; subsequent requests reuse it.
  if (transport_.connected()) transport_.setNoDelay(true);
  diagnostic_.code = payload ? http_.POST(*payload) : http_.GET();
  if (http_.hasHeader("X-Server-Duration-Ms"))
    diagnostic_.serverMs = http_.header("X-Server-Duration-Ms").toInt();
  diagnostic_.length = http_.getSize();
  const bool framingOk = diagnostic_.code == 200 && diagnostic_.length > 0 && diagnostic_.length <= 1024;
  response = "";
  if (framingOk) {
    response.reserve(diagnostic_.length);
    auto *stream = http_.getStreamPtr();
    // Bound body size and wall time; avoid getString() hiding a partial-read error.
    while (stream && response.length() < size_t(diagnostic_.length) &&
           uint32_t(millis() - started) < NetworkConfig::RESPONSE_LIMIT_MS) {
      if (stream->available()) {
        const int byte = stream->read();
        if (byte >= 0) response += char(byte);
      } else if (!stream->connected()) break;
      else vTaskDelay(pdMS_TO_TICKS(1));
    }
  }
  diagnostic_.received = response.length();
  diagnostic_.duration = millis() - started;
  const char *failure = httpResponseError(diagnostic_.code, diagnostic_.length, diagnostic_.received,
                                          diagnostic_.duration, NetworkConfig::RESPONSE_LIMIT_MS);
  http_.end(); // HTTP/1.1 can retain the one owned socket after the full body is drained.
  if (failure) {
    transport_.stop();
    logResult(failure, false);
  }
  return failure == nullptr;
}
bool DeviceClient::poll() {
  const uint32_t requestGeneration = generation();
  const uint32_t started = millis();
  String response;
  String path = "/api/device/command?device_session=" + session_;
  // A recovery GET must revoke the browser's old epoch even if its MOVE is still live.
  // Retrying this STOP is safe; successful steady-state polling never sends the flag.
  if (!backendReady_.load()) path += "&require_stop=true";
  if (!request(path, nullptr, response)) return false;
  StaticJsonDocument<1024> doc;
  const auto parse = deserializeJson(doc, response);
  if (parse) { logResult(String("parse_error:") + parse.c_str(), false); return false; }
  if (!doc.is<JsonObject>() ||
      !doc["server_id"].is<const char *>() || !doc["control_epoch"].is<const char *>() ||
      !doc["seq"].is<uint64_t>() || !doc["speed"].is<int>() || !doc["valid_for_ms"].is<uint32_t>() ||
      !doc["direction"].is<const char *>()) {
    logResult("invalid_command_schema", false);
    return false;
  }
  RemoteCommand frame;
  frame.serverId = doc["server_id"].as<const char *>();
  frame.epoch = doc["control_epoch"].as<const char *>();
  frame.seq = doc["seq"].as<uint64_t>();
  frame.speed = doc["speed"].as<int>();
  frame.ttl = doc["valid_for_ms"].as<uint32_t>();
  diagnostic_.seq = frame.seq;
  diagnostic_.ttl = frame.ttl;
  const bool knownMotion = parseMotion(doc["direction"], frame.motion);
  diagnostic_.motion = frame.motion;
  diagnostic_.commandKnown = knownMotion;
  diagnostic_.expiresAt = frame.motion == Core::Motion::STOP ? 0 : started + frame.ttl;
  diagnostic_.remaining = frame.ttl ? int32_t(diagnostic_.expiresAt - millis()) : 0;
  if (!knownMotion ||
      !lease_.accept(frame, started, millis())) {
    logResult(String("valid_json:policy_rejected:") + (lease_.error() ? lease_.error() : "unknown_motion"), false);
    return false;
  }
  diagnostic_.remaining = frame.motion == Core::Motion::STOP ? 0 : int32_t(lease_.command().expiresAt - millis());
  diagnostic_.expiresAt = lease_.command().expiresAt;
  if (!wifi_.connected() || generation() != requestGeneration) {
    logResult("valid_json:stale_generation", false);
    return false;
  }
  const bool wasReady = backendReady_.exchange(true);
  callbacks_.apply(lease_.command(), requestGeneration);
  const bool transition = !commandLogged_ || frame.motion != lastLoggedMotion_ || frame.speed != lastLoggedSpeed_;
  logResult("valid:command_accepted", true, transition);
  commandLogged_ = true;
  lastLoggedMotion_ = frame.motion;
  lastLoggedSpeed_ = frame.speed;
  if (!wasReady && (!handshakeLogged_ || uint32_t(millis() - lastHandshakeLog_) >= NetworkConfig::ERROR_LOG_MS)) {
    handshakeLogged_ = true;
    lastHandshakeLog_ = millis();
    Serial.printf("[SERVER][INFO] Backend synchronized by STOP handshake session=%s\n", session_.c_str());
  }
  return true;
}

bool DeviceClient::sendTelemetry() {
  const uint32_t requestGeneration = generation();
  const auto snapshot = callbacks_.snapshot();
  const uint32_t now = millis();
  StaticJsonDocument<2048> doc;
  doc["device_session"] = session_;
  doc["telemetry_seq"] = ++telemetrySeq_;
  doc["uptime_ms"] = now;
  doc["ip"] = WiFi.localIP().toString();
  switch (snapshot.state) {
    case Core::RobotState::MOVING: doc["state"] = "MOVING"; break;
    case Core::RobotState::ERROR: doc["state"] = "ERROR"; break;
    case Core::RobotState::IDLE: doc["state"] = "IDLE"; break;
    default: doc["state"] = "STOPPED";
  }
  if (snapshot.error) doc["error"] = snapshot.error;
  else doc["error"] = nullptr;
  if (snapshot.stopReason) doc["stop_reason"] = snapshot.stopReason;
  else doc["stop_reason"] = nullptr;
  const auto &imu = snapshot.imu;
  // Actual age at report creation. Network transit is not measured by this clock.
  const uint32_t age = uint32_t(now - imu.lastUpdate);
  const uint32_t magAge = uint32_t(now - imu.lastMag);
  bool valid = imu.connected && imu.valid && imu.hasSample && age < Config::IMU_STALE_MS;
  for (size_t i = 0; i < 6; ++i) valid &= std::isfinite(imu.axes[i]);
  bool magValid = valid && imu.magValid && magAge < Config::IMU_STALE_MS;
  for (size_t i = 6; i < 9; ++i) magValid &= std::isfinite(imu.axes[i]);
  auto sample = doc.createNestedObject("imu");
  sample["connected"] = imu.connected;
  // Keep the established wire contract: an already running 13025a4 backend
  // rejects new keys with HTTP 422. Detailed read metadata stays in Serial.
  sample["valid"] = valid;
  if (imu.hasSample) { sample["last_update"] = imu.lastUpdate; sample["age_ms"] = age; }
  else { sample["last_update"] = nullptr; sample["age_ms"] = nullptr; }
  sample["mag_valid"] = magValid;
  if (magValid) sample["mag_age_ms"] = magAge;
  else sample["mag_age_ms"] = nullptr;
  const char *fields[] = {"ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz"};
  for (size_t i = 0; i < 9; ++i) {
    if (i < 6 ? valid : magValid) sample[fields[i]] = imu.axes[i];
    else sample[fields[i]] = nullptr;
  }
  auto motors = doc.createNestedObject("motors");
  for (size_t i = 0; i < Core::WHEEL_COUNT; ++i) {
    auto motor = motors.createNestedObject(Core::wheelName(static_cast<Core::Wheel>(i)));
    motor["commanded_speed"] = snapshot.commanded[i];
    motor["applied_pwm"] = snapshot.applied[i];
    motor["encoder_valid"] = false;
    motor["rpm"] = nullptr; // Encoder remains unimplemented/unverified.
  }
  if (doc.overflowed()) {
    diagnostic_ = {}; diagnostic_.telemetry = true; diagnostic_.url = baseUrl_ + "/api/device/telemetry";
    logResult("outbound_json_overflow", false);
    return false;
  }
  String body, response;
  serializeJson(doc, body);
  if (!request("/api/device/telemetry", &body, response)) return false;
  StaticJsonDocument<128> ack;
  const auto parse = deserializeJson(ack, response);
  const bool schemaOk = !parse && ack.is<JsonObject>() && ack["ok"].is<bool>() && ack["ok"].as<bool>();
  const bool current = wifi_.connected() && generation() == requestGeneration;
  diagnostic_.seq = telemetrySeq_;
  logResult(parse ? String("parse_error:") + parse.c_str() : !schemaOk ? "invalid_ack_schema" :
            !current ? "valid_ack:stale_generation" : "valid:ack_accepted", schemaOk && current);
  return schemaOk && current;
}
void DeviceClient::update() {
  wifi_.update();
  if (!wifi_.connected()) return;
  if (seenGeneration_ != generation()) {
    seenGeneration_ = generation();
    transport_.stop();
    if (session_.isEmpty()) newSession();
    else lease_.reset();
    lastPoll_ = millis() - NetworkConfig::POLL_MS;
    lastTelemetry_ = millis() - NetworkConfig::TELEMETRY_MS;
  }
  if (int32_t(millis() - nextAttempt_) < 0) return;
  if (uint32_t(millis() - lastPoll_) >= NetworkConfig::POLL_MS) {
    lastPoll_ = millis();
    if (!poll()) {
      invalidate("Backend command unavailable");
      nextAttempt_ = millis() + backoff_.failed();
      return;
    }
  }
  if (ready() && uint32_t(millis() - lastTelemetry_) >= NetworkConfig::TELEMETRY_MS) {
    lastTelemetry_ = millis();
    if (!sendTelemetry()) {
      invalidate("Backend telemetry unavailable");
      nextAttempt_ = millis() + backoff_.failed();
    } else backoff_.recovered();
  }
}
}
