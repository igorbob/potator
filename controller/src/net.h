#pragma once

#include <Arduino.h>

// Wi-Fi: join the configured network; if that doesn't succeed within
// config::WIFI_CONNECT_TIMEOUT_MS, start an access point instead. Non-blocking.
namespace net {

enum class State : uint8_t { Connecting, Station, AccessPoint };

void begin();
void loop(uint32_t now);

State state();
const char* stateName();
String ip();
int rssi();  // 0 when not in station mode

}  // namespace net
