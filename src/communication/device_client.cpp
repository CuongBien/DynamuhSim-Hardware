#include "communication/device_client.h"
#include "communication/http_response.h"
#include <WiFi.h>
#include <esp_system.h>
#include <algorithm>
#include <cmath>
#include <cstring>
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
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT && defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE
  // Never block motor/network tasks if USB is plugged in while no host terminal drains COM.
  Serial.setTxTimeoutMs(0);
#endif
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
  const char *error = diagnostic_.code < 0 ? "transport_error" : "none";
  Serial.printf("[SERVER][%s] %s url=%s duration_ms=%lu handler_ms=%d rssi_dbm=%ld status=%d error=%s bytes=%u/%d json=%s session=%s command=%s seq=%llu ttl_ms=%lu expiry_ms=%lu remaining_ms=%ld suppressed=%lu\n",
                accepted ? "INFO" : "WARN", diagnostic_.telemetry ? "POST" : "GET", diagnostic_.url.c_str(),
                static_cast<unsigned long>(diagnostic_.duration), diagnostic_.serverMs,
                static_cast<long>(WiFi.RSSI()), diagnostic_.code, error,
                unsigned(diagnostic_.received), diagnostic_.length, validation.c_str(), session_.c_str(),
                diagnostic_.commandKnown ? motionName(diagnostic_.motion) : "N/A",
                static_cast<unsigned long long>(diagnostic_.seq), static_cast<unsigned long>(diagnostic_.ttl),
                static_cast<unsigned long>(diagnostic_.expiresAt),
                static_cast<long>(diagnostic_.remaining), static_cast<unsigned long>(suppressed_[slot]));
  suppressed_[slot] = 0;
}
namespace {
bool startsWithIgnoreCase(const String &line, const char *prefix, String &valueOut) {
  const size_t prefixLen = std::strlen(prefix);
  if (line.length() < prefixLen) return false;
  if (strncasecmp(line.c_str(), prefix, prefixLen) != 0) return false;
  valueOut = line.substring(prefixLen);
  valueOut.trim();
  return true;
}
}
bool DeviceClient::request(const String &path, const String *payload, String &response) {
  diagnostic_ = {};
  diagnostic_.url = baseUrl_ + path;
  diagnostic_.telemetry = payload != nullptr;
  diagnostic_.seq = payload ? telemetrySeq_ : 0;

  // Send the entire HTTP request (headers + optional JSON body) in one write
  // so Windows TCP Delayed ACK (~200 ms) does not stall split header/body writes.
  String req;
  req.reserve(256 + (payload ? payload->length() : 0));
  req += payload ? "POST " : "GET ";
  req += path;
  req += " HTTP/1.1\r\nHost: ";
  req += NetworkConfig::SERVER_HOST;
  req += ":";
  req += String(NetworkConfig::SERVER_PORT);
  req += "\r\nAuthorization: Bearer ";
  req += NetworkConfig::TOKEN;
  req += "\r\nConnection: keep-alive\r\n";
  if (payload) {
    req += "Content-Type: application/json\r\nContent-Length: ";
    req += String(payload->length());
    req += "\r\n\r\n";
    req += *payload;
  } else {
    req += "\r\n";
  }

  const uint32_t opStarted = millis();
  for (int attempt = 0; attempt < 2; ++attempt) {
    diagnostic_.code = -1;
    diagnostic_.length = -1;
    diagnostic_.received = 0;
    diagnostic_.duration = 0;
    diagnostic_.serverMs = -1;
    response = "";

    const uint32_t started = millis();
    const bool wasReused = transport_.connected();
    if (!wasReused) {
      transport_.stop();
      if (!transport_.connect(NetworkConfig::SERVER_HOST, NetworkConfig::SERVER_PORT,
                              NetworkConfig::HTTP_CONNECT_TIMEOUT_MS)) {
        diagnostic_.code = -1;
        diagnostic_.duration = millis() - started;
        logResult("not_parsed:http_connect_failed", false);
        return false;
      }
    }
    transport_.setNoDelay(true);
    transport_.setTimeout(NetworkConfig::HTTP_READ_TIMEOUT_MS);
    while (transport_.available() > 0) transport_.read();

    const uint8_t *raw = reinterpret_cast<const uint8_t *>(req.c_str());
    size_t sentTotal = 0;
    const size_t reqLen = req.length();
    bool sendFailed = false;
    while (sentTotal < reqLen) {
      const size_t written = transport_.write(raw + sentTotal, reqLen - sentTotal);
      if (written == 0) {
        sendFailed = true;
        break;
      }
      sentTotal += written;
    }
    if (sendFailed) {
      transport_.stop();
      diagnostic_.code = -2;
      diagnostic_.duration = millis() - started;
      if (attempt == 0 && wasReused) continue;
      logResult("not_parsed:http_send_failed", false);
      return false;
    }

    String rx;
    rx.reserve(1024);
    int headerEnd = -1;
    uint32_t lastData = millis();
    uint8_t buf[256];
    while (headerEnd < 0 &&
           uint32_t(millis() - lastData) < NetworkConfig::HTTP_READ_TIMEOUT_MS &&
           uint32_t(millis() - started) < NetworkConfig::RESPONSE_LIMIT_MS) {
      const int avail = transport_.available();
      if (avail > 0) {
        const int toRead = std::min<int>(avail, sizeof(buf));
        const int n = transport_.read(buf, toRead);
        if (n > 0) {
          if (rx.length() + size_t(n) > 3072) {
            transport_.stop();
            diagnostic_.code = -3;
            diagnostic_.duration = millis() - started;
            logResult("not_parsed:header_too_large", false);
            return false;
          }
          rx.concat(reinterpret_cast<const char *>(buf), n);
          lastData = millis();
          headerEnd = rx.indexOf("\r\n\r\n");
        }
      } else if (!transport_.connected()) {
        break;
      } else {
        vTaskDelay(pdMS_TO_TICKS(1));
      }
    }

    if (headerEnd < 0) {
      transport_.stop();
      diagnostic_.code = -11;
      diagnostic_.duration = millis() - started;
      const bool canRetry = attempt == 0 && (wasReused || uint32_t(millis() - opStarted) < 260);
      if (canRetry) continue;
      logResult("not_parsed:header_timeout", false);
      return false;
    }

    const String headers = rx.substring(0, headerEnd);
    bool serverClose = false;
    bool chunked = false;
    int lineStart = 0;
    bool firstLine = true;
    while (lineStart < int(headers.length())) {
      int lineEnd = headers.indexOf("\r\n", lineStart);
      if (lineEnd < 0) lineEnd = headers.length();
      String line = headers.substring(lineStart, lineEnd);
      lineStart = lineEnd + 2;
      if (firstLine) {
        firstLine = false;
        const int sp = line.indexOf(' ');
        if (sp > 0) diagnostic_.code = line.substring(sp + 1).toInt();
        continue;
      }
      String val;
      if (startsWithIgnoreCase(line, "Content-Length:", val)) {
        diagnostic_.length = val.toInt();
      } else if (startsWithIgnoreCase(line, "X-Server-Duration-Ms:", val)) {
        diagnostic_.serverMs = val.toInt();
      } else if (startsWithIgnoreCase(line, "Connection:", val)) {
        val.toLowerCase();
        if (val.indexOf("close") >= 0 && val.indexOf("keep-alive") < 0) serverClose = true;
      } else if (startsWithIgnoreCase(line, "Transfer-Encoding:", val)) {
        val.toLowerCase();
        if (val.indexOf("chunked") >= 0) chunked = true;
      }
    }

    response = rx.substring(headerEnd + 4);
    const bool framingOk = !chunked && diagnostic_.code == 200 &&
                           diagnostic_.length > 0 && diagnostic_.length <= 1024;
    if (framingOk) {
      if (response.length() > size_t(diagnostic_.length))
        response.remove(size_t(diagnostic_.length));
      response.reserve(diagnostic_.length);
      while (response.length() < size_t(diagnostic_.length) &&
             uint32_t(millis() - lastData) < NetworkConfig::HTTP_READ_TIMEOUT_MS &&
             uint32_t(millis() - started) < NetworkConfig::RESPONSE_LIMIT_MS) {
        const int avail = transport_.available();
        if (avail > 0) {
          const size_t remainingBytes = size_t(diagnostic_.length) - response.length();
          const int toRead = std::min<int>(avail, std::min<int>(sizeof(buf), int(remainingBytes)));
          const int n = transport_.read(buf, toRead);
          if (n > 0) {
            response.concat(reinterpret_cast<const char *>(buf), n);
            lastData = millis();
          }
        } else if (!transport_.connected()) {
          break;
        } else {
          vTaskDelay(pdMS_TO_TICKS(1));
        }
      }
    }

    diagnostic_.received = response.length();
    diagnostic_.duration = millis() - started;
    const char *failure = chunked ? "not_parsed:chunked_unsupported" :
                          httpResponseError(diagnostic_.code, diagnostic_.length, diagnostic_.received,
                                            diagnostic_.duration, NetworkConfig::RESPONSE_LIMIT_MS);
    if (failure || serverClose) {
      transport_.stop();
      if (failure) logResult(failure, false);
    }
    return failure == nullptr;
  }
  return false;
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
  static uint8_t pollFailures = 0;
  static uint8_t telemetryFailures = 0;
  wifi_.update();
  if (!wifi_.connected()) return;
  if (seenGeneration_ != generation()) {
    seenGeneration_ = generation();
    pollFailures = 0;
    telemetryFailures = 0;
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
      ++pollFailures;
      if (ready() && pollFailures < 2) {
        // Retry once in 20 ms without revoking the synchronized browser epoch;
        // CommandLease/motorTask still enforce strict per-command TTL safety.
        lastPoll_ = millis() - (NetworkConfig::POLL_MS - 20);
        return;
      }
      pollFailures = 0;
      telemetryFailures = 0;
      invalidate("Backend command unavailable");
      nextAttempt_ = millis() + backoff_.failed();
      return;
    }
    pollFailures = 0;
    backoff_.recovered();
  }
  if (ready() && uint32_t(millis() - lastTelemetry_) >= NetworkConfig::TELEMETRY_MS) {
    lastTelemetry_ = millis();
    if (!sendTelemetry()) {
      ++telemetryFailures;
      if (diagnostic_.code != 409 && telemetryFailures < 2) {
        lastTelemetry_ = millis() - (NetworkConfig::TELEMETRY_MS - 20);
        return;
      }
      pollFailures = 0;
      telemetryFailures = 0;
      invalidate("Backend telemetry unavailable");
      nextAttempt_ = millis() + backoff_.failed();
    } else {
      telemetryFailures = 0;
      backoff_.recovered();
    }
  }
}
}
