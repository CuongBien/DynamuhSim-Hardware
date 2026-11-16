// Reuse the real driver unchanged. Only this translation unit redirects its
// textual diagnostics; the shared Serial stream must contain XRCE frames only.
#include <Arduino.h>
#include <Wire.h>
#include "drivers/imu_driver.h"
#ifdef Serial
#undef Serial
#endif
namespace {
struct QuietImuLog {
  void println(const char *) {}
  template<class... T> void printf(const char *, T...) {}
} quietImuLog;
}
#define Serial quietImuLog
#include "../../src/drivers/imu_driver.cpp"
#undef Serial
