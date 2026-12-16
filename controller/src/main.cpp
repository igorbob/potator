// Rotato controller - rotating platform on two hoverboards, ESP32-S3.
//
// Module overview:
//   angle_sensor  AS5600: multi-turn platform angle and speed
//   hoverboard    UART protocol to one hoverboard mainboard (baud rate auto-detect)
//   control       speed loop (PID + feedforward), setpoint ramps, angle profile
//   motion        modes (idle/stop/speed/angle/torque/program) -> torque command
//   settings      tuning, spin program and zero offset, persisted in NVS
//   commands      queue from the web task to this loop
//   net           Wi-Fi station with access point fallback
//   web           web UI, WebSocket control + telemetry, OTA
//   status_led    link LEDs and on-board RGB LED

#include <Arduino.h>
#include <LittleFS.h>
#include <Wire.h>

#include "angle_sensor.h"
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

AngleSensor sensor(Wire);
Motion motion;
Settings current;

uint32_t lastControlUs = 0;  // scheduled time of the last control step
uint32_t lastStepUs = 0;     // actual time of the last control step
uint32_t lastTelemetryMs = 0;
uint32_t lastStatusMs = 0;
bool saveDue = false;
uint32_t lastChangeMs = 0;

double platformPosition() { return sensor.position() - current.zeroOffset; }

web::View view() {
  return {motion, sensor, boards, NUM_BOARDS, platformPosition()};
}

void settingsChanged(uint32_t now) {
  saveDue = true;
  lastChangeMs = now;
  web::sendSettings(current);
}

void applyTuning(const Tuning& requested, uint32_t now) {
  const Tuning t = requested.sanitized();
  if (t == current.tuning) {
    web::sendSettings(current);  // echo, so the client shows the clamped values
    return;
  }
  current.tuning = t;
  motion.setTuning(t);
  sensor.setBandwidth(t.velBandwidthHz);
  settingsChanged(now);
}

void handleCommand(const Command& cmd, uint32_t now) {
  using T = Command::Type;
  switch (cmd.type) {
    case T::Ping:
      motion.feedWatchdog(now);
      break;
    case T::Stop:
      motion.stop();
      Serial.println("[main] stop");
      break;
    case T::Release:
      motion.release();
      Serial.println("[main] release");
      break;
    case T::SetSpeed:
      motion.setSpeed(cmd.value, now);
      break;
    case T::SetTorque:
      motion.setTorque(cmd.value, now);
      break;
    case T::GoToAngle:
      if (!motion.goToAngle(cmd.value, cmd.direction)) Serial.println("[main] goto: no sensor");
      break;
    case T::MoveBy:
      if (!motion.moveBy(cmd.value)) Serial.println("[main] move: no sensor");
      break;
    case T::SetZero: {
      if (!sensor.ok()) {
        Serial.println("[main] zero: no sensor");
        break;
      }
      const double oldOffset = current.zeroOffset;
      // Only the angle within a turn matters; keeping the offset in [0, 360) keeps it small.
      // The platform then reads a whole number of turns, i.e. 0 degrees.
      current.zeroOffset = fmod(sensor.position(), 360.0);
      if (current.zeroOffset < 0) current.zeroOffset += 360.0;
      motion.shiftPosition(current.zeroOffset - oldOffset);
      Serial.printf("[main] zero set (sensor at %.2f deg)\n", current.zeroOffset);
      settingsChanged(now);
      break;
    }
    case T::SetTuning:
      applyTuning(cmd.tuning, now);
      break;
    case T::ResetTuning:
      applyTuning(Tuning::defaults(), now);
      break;
    case T::SetProgram: {
      const Program p = cmd.program.sanitized();
      if (p != current.program) {
        current.program = p;
        motion.setProgram(p);
        settingsChanged(now);
      } else {
        web::sendSettings(current);
      }
      break;
    }
    case T::StartProgram:
      motion.startProgram(now);
      break;
    case T::StartSpinNow:
      motion.startSpinNow(now);
      break;
    case T::SendFullState:
      web::sendSettings(current);
      web::sendStatus(view(), now);
      break;
  }
}

void controlStep(uint32_t nowMs, float dt) {
  sensor.update(nowMs, dt);
  const Motion::Input in{nowMs, dt, platformPosition(), sensor.velocity(), sensor.ok()};
  const Motion::Fault before = motion.fault();
  const int16_t torque = motion.update(in);
  if (motion.fault() != before && motion.fault() != Motion::Fault::None) {
    Serial.printf("[main] FAULT: %s\n", Motion::faultName(motion.fault()));
  }
  for (auto* hb : boards) hb->sendTorque(torque);
}

void updateLeds(uint32_t now) {
  size_t connected = 0;
  for (size_t i = 0; i < NUM_BOARDS; i++) {
    const bool c = boards[i]->connected(now);
    status_led::setLink(i, c);
    connected += c;
  }

  using R = status_led::Rgb;
  if (motion.fault() != Motion::Fault::None) status_led::setRgb(R::Fault);
  else if (connected == NUM_BOARDS) status_led::setRgb(R::AllConnected);
  else if (connected > 0) status_led::setRgb(R::SomeConnected);
  else status_led::setRgb(R::NoneConnected);
}

}  // namespace

void setup() {
  Serial.begin(config::DEBUG_BAUD);

  const uint32_t start = millis();
  for (auto* hb : boards) hb->begin(start);
  // Command zero torque right away; the control loop keeps this up until told otherwise.
  for (auto* hb : boards) hb->sendTorque(0);

  const int ledPins[] = {config::HB1_LED, config::HB2_LED};
  status_led::begin(ledPins, NUM_BOARDS);

  Serial.println("\n[main] Rotato starting");

  if (!LittleFS.begin(/*formatOnFail=*/false)) {
    Serial.println("[main] LittleFS mount failed - upload the web UI with: pio run -t uploadfs");
  }

  current = settings::load();
  sensor.begin(config::SENSOR_SDA, config::SENSOR_SCL, config::SENSOR_I2C_HZ);
  sensor.setBandwidth(current.tuning.velBandwidthHz);

  commands::begin();
  net::begin();
  web::begin();

  const uint32_t now = millis();
  motion.begin(current.tuning, current.program, now);
  Serial.printf("[main] program %s\n", current.program.autostart ? "autostarts" : "idle until started");

  lastControlUs = lastStepUs = micros();
  lastTelemetryMs = lastStatusMs = now;
}

void loop() {
  const uint32_t now = millis();

  for (auto* hb : boards) hb->poll(now);

  Command cmd;
  while (commands::pop(cmd)) handleCommand(cmd, now);

  const uint32_t nowUs = micros();
  const uint32_t sinceUs = nowUs - lastControlUs;
  if (sinceUs >= config::CONTROL_PERIOD_US) {
    // Keep a steady cadence, but don't try to catch up after a long stall.
    lastControlUs = sinceUs > 4 * config::CONTROL_PERIOD_US ? nowUs
                                                             : lastControlUs + config::CONTROL_PERIOD_US;
    const uint32_t dtUs = nowUs - lastStepUs;
    lastStepUs = nowUs;
    controlStep(now, dtUs / 1e6f);
  }

  if (web::hasClients()) {
    if (now - lastTelemetryMs >= config::TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      web::sendTelemetry(view(), now);
    }
    if (now - lastStatusMs >= config::STATUS_BROADCAST_INTERVAL_MS) {
      lastStatusMs = now;
      web::sendStatus(view(), now);
    }
  }

  if (saveDue && now - lastChangeMs >= config::SETTINGS_SAVE_DELAY_MS) {
    saveDue = false;
    Serial.println(settings::save(current) ? "[main] settings saved" : "[main] settings save FAILED");
  }

  updateLeds(now);
  net::loop(now);
  web::loop();
}
