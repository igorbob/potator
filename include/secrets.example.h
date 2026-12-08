#pragma once

// Copy this file to include/secrets.h and fill in your values.
// secrets.h is git-ignored.

// Network to join on boot. If it can't be joined, the device starts its own access point.
#define WIFI_SSID     "your network"
#define WIFI_PASSWORD "your password"

// Fallback access point (password must be at least 8 characters).
#define AP_SSID       "ROTATO"
#define AP_PASSWORD   "change-me"

// Credentials for the OTA page at /update. Leave OTA_USER empty to disable auth.
#define OTA_USER      ""
#define OTA_PASSWORD  ""
