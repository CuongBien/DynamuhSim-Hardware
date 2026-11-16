#include "communication/wifi_client.h"
#include <Arduino.h>
#include <WiFi.h>
#include "config/network.h"

namespace Communication {
void WifiClient::begin(LostHandler onLost, void *context) {
  WiFi.persistent(false);
  WiFi.onEvent([this, onLost, context](WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) linkUp_.store(true);
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED || event == ARDUINO_EVENT_WIFI_STA_LOST_IP) {
      linkUp_.store(false);
      lastReason_.store(event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED ? info.wifi_sta_disconnected.reason : 0);
      lostPending_.store(true);
      onLost(context); // Only atomic state + STOP mailbox; no HTTP/logging here.
    }
  });
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  lastAttempt_ = millis();
  WiFi.begin(NetworkConfig::SSID, NetworkConfig::PASSWORD); // No wait-for-connect loop.
  // Control traffic should not wait for AP beacon/DTIM power-save buffering.
  Serial.printf("[WIFI][%s] Modem sleep disabled for control latency\n",
                WiFi.setSleep(false) ? "INFO" : "WARN");
  Serial.println("[WIFI][INFO] STA connection started");
}
void WifiClient::update() {
  const bool connectedNow = connected() && WiFi.status() == WL_CONNECTED;
  if (connectedNow && !reportedConnected_)
    Serial.printf("[WIFI][INFO] LAN connected, ESP32 IP=%s\n", WiFi.localIP().toString().c_str());
  if (!connectedNow && reportedConnected_)
    Serial.println("[WIFI][WARN] LAN disconnected; motor STOP requested");
  reportedConnected_ = connectedNow;
  if (lostPending_.exchange(false) &&
      (!errorLogged_ || uint32_t(millis() - lastErrorLog_) >= NetworkConfig::ERROR_LOG_MS)) {
    errorLogged_ = true;
    lastErrorLog_ = millis();
    Serial.printf("[WIFI][WARN] STA disconnected/not connected, reason=%u; reconnect remains active\n", lastReason_.load());
  }
  if (!connectedNow && uint32_t(millis() - lastAttempt_) >= NetworkConfig::WIFI_RETRY_MS) {
    lastAttempt_ = millis();
    WiFi.reconnect();
    Serial.println("[WIFI][INFO] STA reconnect requested");
  }
}
}
