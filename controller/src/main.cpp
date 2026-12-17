// Rotato controller - rotating platform on two hoverboards, ESP32-S3.
//
// Module overview:
//   angle_sensor      AS5600 on I2C -> position_tracker: multi-turn angle and speed
//   hoverboard        one hoverboard mainboard over UART (baud rate auto-detect), wire
//                     format in hoverboard_protocol
//   control           speed loop (PID + feedforward), setpoint ramps, angle profile
//   motion            modes (idle/stop/speed/angle/torque/program) -> torque command
//   settings          tuning, spin program and zero offset; settings_nvs persists them
//   commands      queue from the web task to this loop
//   net           Wi-Fi station with access point fallback
//   web           web UI, WebSocket control + telemetry, OTA
//   status_led    link LEDs and on-board RGB LED

#include <Arduino.h>
#include <LittleFS.h>
#include <Wire.h>
#include <esp_system.h>

#include <algorithm>

#include "angle_sensor.h"
#include "commands.h"
#include "config.h"
#include "hoverboard.h"
#include "motion.h"
#include "net.h"
#include "settings.h"
#include "status_led.h"
#include "util.h"
#include "web.h"

namespace {

Hoverboard hb1(Serial1, config::HB1_RX, config::HB1_TX, "HB1");
Hoverboard hb2(Serial2, config::HB2_RX, config::HB2_TX, "HB2");
Hoverboard* const boards[] = {&hb1, &hb2};
constexpr size_t NUM_BOARDS = sizeof(boards) / sizeof(boards[0]);

AngleSensor sensor(Wire);
Motion motion;
Settings activeSettings;

uint32_t scheduledStepUs = 0;  // when the last control step was due
uint32_t lastStepUs = 0;       // when the last control step actually ran
web::LoopTiming timing;        // since the last status broadcast
uint32_t lastTelemetryMs = 0;
uint32_t lastStatusMs = 0;
bool settingsDirty = false;    // changed, not yet written to flash
uint32_t settingsChangedMs = 0;
const char* resetReason = "";

double platformPosition() { return sensor.position() - activeSettings.zeroOffset; }

web::View view() {
  return {motion, sensor, boards, NUM_BOARDS, platformPosition(), timing, resetReason};
}

const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "reset pin";
    case ESP_RST_SW: return "restart";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "watchdog";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    default: return "unknown";
  }
}

void settingsChanged(uint32_t now) {
  settingsDirty = true;
  settingsChangedMs = now;
  web::sendSettings(activeSettings);
}

void applyTuning(const Tuning& requested, uint32_t now) {
  const Tuning t = requested.sanitized();
  if (t == activeSettings.tuning) {
    web::sendSettings(activeSettings);  // echo, so the client shows the clamped values
    return;
  }
  activeSettings.tuning = t;
  motion.setTuning(t);
  sensor.setBandwidth(t.velBandwidthHz);
  settingsChanged(now);
}

void refused(const char* what) { Serial.printf("[main] %s refused (no sensor or bad value)\n", what); }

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
      if (!motion.setSpeed(cmd.value, now)) refused("speed");
      break;
    case T::SetTorque:
      if (!motion.setTorque(cmd.value, now)) refused("torque");
      break;
    case T::GoToAngle:
      if (!motion.goToAngle(cmd.value, cmd.direction)) refused("goto");
      break;
    case T::MoveBy:
      if (!motion.moveBy(cmd.value)) refused("move");
      break;
    case T::SetZero: {
      if (!sensor.ok()) {
        Serial.println("[main] zero: no sensor");
        break;
      }
      const double oldOffset = activeSettings.zeroOffset;
      // Only the angle within a turn matters; keeping the offset in [0, 360) keeps it small.
      // The platform then reads a whole number of turns, i.e. 0 degrees.
      activeSettings.zeroOffset = util::wrap360(sensor.position());
      motion.shiftPosition(activeSettings.zeroOffset - oldOffset);
      Serial.printf("[main] zero set (sensor at %.2f deg)\n", activeSettings.zeroOffset);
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
      if (p != activeSettings.program) {
        activeSettings.program = p;
        motion.setProgram(p);
        settingsChanged(now);
      } else {
        web::sendSettings(activeSettings);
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
      web::sendSettings(activeSettings);
      web::sendStatus(view(), now);
      break;
  }
}

bool anyBoardConnected(uint32_t now) {
  for (auto* hb : boards) {
    if (hb->connected(now)) return true;
  }
  return false;
}

void controlStep(uint32_t nowMs, float dt) {
  sensor.update(nowMs, dt);
  const Motion::Input in{nowMs, dt, platformPosition(), sensor.velocity(), sensor.ok(),
                         anyBoardConnected(nowMs)};
  const bool wasPaused = motion.paused();
  const Motion::Fault before = motion.fault();
  const int16_t torque = motion.update(in);
  if (motion.fault() != before && motion.fault() != Motion::Fault::None) {
    Serial.printf("[main] FAULT: %s\n", Motion::faultName(motion.fault()));
  }
  if (motion.paused() != wasPaused) {
    Serial.println(motion.paused() ? "[main] no hoverboard connected: paused" : "[main] resumed");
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

void scheduleControlStep() {
  const uint32_t nowUs = micros();
  const uint32_t sinceUs = nowUs - scheduledStepUs;
  if (sinceUs < config::CONTROL_PERIOD_US) return;

  // Keep a steady cadence, but don't try to catch up after a long stall.
  scheduledStepUs = sinceUs > 4 * config::CONTROL_PERIOD_US
                        ? nowUs
                        : scheduledStepUs + config::CONTROL_PERIOD_US;

  const uint32_t gapUs = nowUs - lastStepUs;
  lastStepUs = nowUs;
  timing.maxStepGapUs = std::max(timing.maxStepGapUs, gapUs);
  if (gapUs > 2 * config::CONTROL_PERIOD_US) timing.lateSteps++;

  controlStep(millis(), std::min(gapUs, config::CONTROL_MAX_STEP_US) / 1e6f);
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

  resetReason = resetReasonName(esp_reset_reason());
  Serial.printf("\n[main] Rotato starting (last reset: %s)\n", resetReason);

  if (!LittleFS.begin(/*formatOnFail=*/false)) {
    Serial.println("[main] LittleFS mount failed - upload the web UI with: pio run -t uploadfs");
  }

  activeSettings = settings::load();
  sensor.begin(config::SENSOR_SDA, config::SENSOR_SCL, config::SENSOR_I2C_HZ);
  sensor.setBandwidth(activeSettings.tuning.velBandwidthHz);

  commands::begin();
  net::begin();
  web::begin();

  const uint32_t now = millis();
  motion.begin(activeSettings.tuning, activeSettings.program, now);
  Serial.printf("[main] program %s\n",
                activeSettings.program.autostart ? "autostarts" : "idle until started");

  scheduledStepUs = lastStepUs = micros();
  lastTelemetryMs = lastStatusMs = now;

  // From here on, a loop() that hangs for 5 s reboots the controller (see config.h).
  enableLoopWDT();
}

void loop() {
  const uint32_t now = millis();

  for (auto* hb : boards) hb->poll(now);

  Command cmd;
  while (commands::pop(cmd)) handleCommand(cmd, now);

  scheduleControlStep();

  if (web::hasClients()) {
    if (now - lastTelemetryMs >= config::TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      web::sendTelemetry(view(), now);
    }
    if (now - lastStatusMs >= config::STATUS_BROADCAST_INTERVAL_MS) {
      lastStatusMs = now;
      web::sendStatus(view(), now);
      timing = {};
    }
  }

  if (settingsDirty && now - settingsChangedMs >= config::SETTINGS_SAVE_DELAY_MS) {
    settingsDirty = false;
    Serial.println(settings::save(activeSettings) ? "[main] settings saved"
                                                  : "[main] settings save FAILED");
  }

  updateLeds(now);
  net::loop(now);
  web::loop();
}
