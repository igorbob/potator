#pragma once

#include <Arduino.h>

// Compile-time configuration. Credentials live in secrets.h (not committed).

namespace config {

// ---------------------------------------------------------------- pins
// Hoverboard 1 -> Serial1, hoverboard 2 -> Serial2.
constexpr int HB1_TX  = 9;
constexpr int HB1_RX  = 10;
constexpr int HB1_LED = 11;

constexpr int HB2_TX  = 6;
constexpr int HB2_RX  = 5;
constexpr int HB2_LED = 4;

// On-board WS2812 (GPIO48 on the ESP32-S3 DevKitC variant).
constexpr int STATUS_RGB_PIN = RGB_BUILTIN;

// ---------------------------------------------------------------- serial
constexpr uint32_t DEBUG_BAUD = 115200;
constexpr uint32_t HOVER_BAUD = 115200;

// ---------------------------------------------------------------- hoverboard link
constexpr uint32_t HOVER_SEND_INTERVAL_MS = 100;  // command frame period
constexpr uint32_t HOVER_LINK_TIMEOUT_MS  = 500;  // no valid feedback for this long = disconnected

// ---------------------------------------------------------------- motion
// Speeds are in hoverboard command units (firmware range -1000..1000).
constexpr int16_t  MAX_SPEED         = 400;   // hard clamp on any commanded speed
constexpr float    RAMP_RATE_PER_S   = 50.0f; // max change of commanded speed per second

// Manual slider (0..MANUAL_SLIDER_MAX) is mapped to a speed: values <= deadzone give 0,
// larger values get MANUAL_SPEED_OFFSET added to skip the range where the platform
// doesn't move. Same mapping as the old firmware.
constexpr int16_t  MANUAL_SLIDER_MAX     = 200;
constexpr int16_t  MANUAL_SLIDER_DEADZONE = 4;
constexpr int16_t  MANUAL_SPEED_OFFSET   = 100;

// In manual mode the platform is stopped (ramped down) when no web client has
// sent anything for this long. 0 disables the watchdog.
constexpr uint32_t MANUAL_WATCHDOG_MS = 5000;

// ---------------------------------------------------------------- automatic program defaults
// Used on first boot or when stored settings are missing/invalid.
constexpr uint32_t DEFAULT_SPIN_DELAY_S    = 120;
constexpr uint32_t DEFAULT_SPIN_DURATION_S = 8 * 3600;
constexpr int16_t  DEFAULT_SPIN_SPEED      = 50;
constexpr uint16_t DEFAULT_SPIN_CYCLES     = 1;   // 0 = repeat forever

constexpr uint32_t MAX_SPIN_DELAY_S    = 7 * 24 * 3600;
constexpr uint32_t MAX_SPIN_DURATION_S = 7 * 24 * 3600;
constexpr uint16_t MAX_SPIN_CYCLES     = 10000;

// ---------------------------------------------------------------- network
constexpr const char* HOSTNAME = "rotato";            // also mDNS: http://rotato.local
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;   // then fall back to access point
// Access point fallback addressing (same as the old firmware).
constexpr uint8_t AP_IP[4]     = {192, 168, 1, 104};
constexpr uint8_t AP_NETMASK[4] = {255, 255, 255, 0};

constexpr uint32_t STATUS_BROADCAST_INTERVAL_MS = 500;

}  // namespace config
