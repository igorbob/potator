#include "net.h"

#include <ESPmDNS.h>
#include <WiFi.h>

#include "config.h"
#include "secrets.h"

namespace net {

namespace {
State state_ = State::Connecting;
uint32_t connectStartMs = 0;

void startMdns() {
  if (MDNS.begin(config::HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
  }
}

void startAccessPoint() {
  Serial.println("[net] could not join Wi-Fi, starting access point");
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  const IPAddress ip(config::AP_IP[0], config::AP_IP[1], config::AP_IP[2], config::AP_IP[3]);
  const IPAddress mask(config::AP_NETMASK[0], config::AP_NETMASK[1], config::AP_NETMASK[2],
                       config::AP_NETMASK[3]);
  WiFi.softAPConfig(ip, ip, mask);
  if (WiFi.softAP(AP_SSID, AP_PASSWORD)) {
    Serial.printf("[net] AP \"%s\" up at %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println("[net] failed to start access point");
  }
  state_ = State::AccessPoint;
  startMdns();
}
}  // namespace

void begin() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(config::HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  connectStartMs = millis();
  state_ = State::Connecting;
  Serial.printf("[net] connecting to \"%s\"...\n", WIFI_SSID);
}

void loop(uint32_t now) {
  if (state_ != State::Connecting) return;  // once in STA, the driver handles reconnects

  if (WiFi.status() == WL_CONNECTED) {
    state_ = State::Station;
    Serial.printf("[net] connected, IP %s\n", WiFi.localIP().toString().c_str());
    startMdns();
  } else if (now - connectStartMs > config::WIFI_CONNECT_TIMEOUT_MS) {
    startAccessPoint();
  }
}

State state() { return state_; }

const char* stateName() {
  switch (state_) {
    case State::Connecting: return "connecting";
    case State::Station: return "station";
    case State::AccessPoint: return "ap";
  }
  return "?";
}

String ip() {
  if (state_ == State::AccessPoint) return WiFi.softAPIP().toString();
  return WiFi.localIP().toString();
}

int rssi() { return state_ == State::Station ? WiFi.RSSI() : 0; }

}  // namespace net
