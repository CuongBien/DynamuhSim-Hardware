#pragma once
#include <cstdint>
#if __has_include("config/network_secrets.h")
#include "config/network_secrets.h"
#endif
#ifndef DYNAMUHSIM_WIFI_SSID
#define DYNAMUHSIM_WIFI_SSID ""
#endif
#ifndef DYNAMUHSIM_WIFI_PASSWORD
#define DYNAMUHSIM_WIFI_PASSWORD ""
#endif
#ifndef DYNAMUHSIM_SERVER_HOST
#define DYNAMUHSIM_SERVER_HOST "192.168.1.19"
#endif
#ifndef DYNAMUHSIM_SERVER_PORT
#define DYNAMUHSIM_SERVER_PORT 8000
#endif
#ifndef DYNAMUHSIM_DEVICE_TOKEN
#define DYNAMUHSIM_DEVICE_TOKEN ""
#endif
namespace NetworkConfig {
inline constexpr char SSID[] = DYNAMUHSIM_WIFI_SSID;
inline constexpr char PASSWORD[] = DYNAMUHSIM_WIFI_PASSWORD;
inline constexpr char SERVER_HOST[] = DYNAMUHSIM_SERVER_HOST;
inline constexpr uint16_t SERVER_PORT = DYNAMUHSIM_SERVER_PORT;
inline constexpr char TOKEN[] = DYNAMUHSIM_DEVICE_TOKEN;
inline constexpr uint32_t WIFI_RETRY_MS = 10000;
inline constexpr uint32_t POLL_MS = 50;
inline constexpr uint32_t TELEMETRY_MS = 250;
inline constexpr uint32_t BACKEND_RETRY_MS = 250;
inline constexpr uint32_t BACKEND_MAX_RETRY_MS = 2000;
inline constexpr uint16_t HTTP_CONNECT_TIMEOUT_MS = 250;
inline constexpr uint16_t HTTP_READ_TIMEOUT_MS = 220;
inline constexpr uint16_t RESPONSE_LIMIT_MS = 1500;
// Separate from HTTP timeout: changing transport tolerance must not invalidate all IMU samples.
inline constexpr uint16_t TELEMETRY_AGE_RESERVE_MS = 200;
inline constexpr uint32_t ERROR_LOG_MS = 5000;
}
