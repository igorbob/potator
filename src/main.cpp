// Rotato - rotating platform on two hoverboards, ESP32-S3.
//
// Module overview:
//   hoverboard   UART protocol to one hoverboard mainboard
//   motion       auto program / manual control / ramping -> commanded speed
//   settings     spin program parameters, persisted in NVS
//   commands     queue from the web task to this loop
//   net          Wi-Fi station with access point fallback
//   web          web UI, WebSocket control + telemetry, OTA
//   status_led   link LEDs and on-board RGB LED

#include <Arduino.h>
#include <LittleFS.h>

#include "commands.h"
#include "config.h"
#include "hoverboard.h"
#include "motion.h"
#include "net.h"
#include "settings.h"
#include "status_led.h"
#include "web.h"

namespace {

Hoverboard hb1(Serial1, config::HB1_RX, config::HB1_TX, "HB1");
Hoverboard hb2(Serial2, config::HB2_RX, config::HB2_TX, "HB2");
Hoverboard* const boards[] = {&hb1, &hb2};
constexpr size_t NUM_BOARDS = sizeof(boards) / sizeof(boards[0]);

MotionController motion(SpinSettings::defaults());

uint32_t lastSendMs = 0;
uint32_t lastBroadcastMs = 0;
bool emergencyStopped = false;

void applySettings(const SpinSettings& requested) {
  const SpinSettings s = requested.sanitized();
  if (s != motion.settings()) {
    motion.setSettings(s);
    if (settings::save(s)) {
      Serial.printf("[main] settings saved: delay %lus, duration %lus, speed %d, cycles %u\n",
                    (unsigned long)s.delaySeconds, (unsigned long)s.durationSeconds, s.speed,
                    s.cycles);
    } else {
      Serial.println("[main] failed to save settings");
    }
  }
  web::sendSettings(motion.settings());
}

void handleCommand(const Command& cmd, uint32_t now) {
  using T = Command::Type;
  switch (cmd.type) {
    case T::Ping:
      motion.feedWatchdog(now);
      break;
    case T::EmergencyStop:
      motion.emergencyStop();
      emergencyStopped = true;
      Serial.println("[main] EMERGENCY STOP");
      break;
    case T::SetModeAuto:
      motion.setMode(MotionController::Mode::Auto, now);
      emergencyStopped = false;
      break;
    case T::SetModeManual:
      motion.setMode(MotionController::Mode::Manual, now);
      break;
    case T::SetManualSpeed:
      if (motion.mode() == MotionController::Mode::Manual) {
        motion.setManualSpeed(cmd.value);
        if (cmd.value != 0) emergencyStopped = false;
      }
      break;
    case T::SetSettings:
      applySettings(cmd.settings);
      break;
    case T::StartSpinNow:
      motion.startSpinNow(now);
      break;
    case T::RestartProgram:
      if (motion.mode() == MotionController::Mode::Auto) motion.restartProgram(now);
      break;
    case T::SendFullState:
      web::sendSettings(motion.settings());
      web::sendStatus(motion, boards, NUM_BOARDS, now);
      break;
  }
}

void updateLeds(uint32_t now) {
  size_t connected = 0;
  for (size_t i = 0; i < NUM_BOARDS; i++) {
    const bool c = boards[i]->connected(now);
    status_led::setLink(i, c);
    connected += c;
  }

  using R = status_led::Rgb;
  if (emergencyStopped) status_led::setRgb(R::Stopped);
  else if (connected == NUM_BOARDS) status_led::setRgb(R::AllConnected);
  else if (connected > 0) status_led::setRgb(R::SomeConnected);
  else status_led::setRgb(R::NoneConnected);
}

}  // namespace

void setup() {
  Serial.begin(config::DEBUG_BAUD);

  for (auto* hb : boards) hb->begin(config::HOVER_BAUD);
  // Command standstill right away; the loop keeps this up until the program says otherwise.
  for (auto* hb : boards) hb->sendSpeed(0);

  const int ledPins[] = {config::HB1_LED, config::HB2_LED};
  status_led::begin(ledPins, NUM_BOARDS);

  Serial.println("\n[main] Rotato starting");

  if (!LittleFS.begin(/*formatOnFail=*/false)) {
    Serial.println("[main] LittleFS mount failed - upload the web UI with: pio run -t uploadfs");
  }

  const SpinSettings s = settings::load();
  motion.setSettings(s);
  Serial.printf("[main] settings: delay %lus, duration %lus, speed %d, cycles %u\n",
                (unsigned long)s.delaySeconds, (unsigned long)s.durationSeconds, s.speed,
                s.cycles);

  commands::begin();
  net::begin();
  web::begin();

  const uint32_t now = millis();
  motion.begin(now);
  lastSendMs = lastBroadcastMs = now;
}

void loop() {
  const uint32_t now = millis();

  for (auto* hb : boards) hb->poll();

  Command cmd;
  while (commands::pop(cmd)) handleCommand(cmd, now);

  const int16_t speed = motion.update(now);

  if (now - lastSendMs >= config::HOVER_SEND_INTERVAL_MS) {
    lastSendMs = now;
    for (auto* hb : boards) hb->sendSpeed(speed);
  }

  if (now - lastBroadcastMs >= config::STATUS_BROADCAST_INTERVAL_MS) {
    lastBroadcastMs = now;
    if (web::hasClients()) web::sendStatus(motion, boards, NUM_BOARDS, now);
  }

  updateLeds(now);
  net::loop(now);
  web::loop();
}
