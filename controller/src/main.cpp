// Rotato controller - rotating platform on two hoverboards, ESP32-S3.
//
// Module overview:
//   angle_sensor      AS5600 on I2C -> position_tracker: multi-turn angle and speed
//   hoverboard        one hoverboard mainboard over UART (baud rate auto-detect), wire
//                     format in hoverboard_protocol
//   odometry          wheel hall counts next to the sensor: belt/wheel slip, blocked platform,
//                     runs on the wheels when the sensor fails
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

#include <stdarg.h>

#include <algorithm>

#include "angle_sensor.h"
#include "commands.h"
#include "config.h"
#include "crash_log.h"
#include "hoverboard.h"
#include "motion.h"
#include "net.h"
#include "odometry.h"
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
Odometry odometry;
Motion motion;
Settings activeSettings;

static_assert(sizeof(WheelRatios::ratio) / sizeof(float) == Odometry::NUM_WHEELS,
              "one stored ratio per wheel");
WheelRatios savedRatios{};
uint32_t ratiosSavedMs = 0;

// Last noteworthy odometry event, for the web UI (there is no USB while the platform spins).
char odoEvent[96] = "";
uint32_t odoEventMs = 0;

uint32_t scheduledStepUs = 0;  // when the last control step was due
uint32_t lastStepUs = 0;       // when the last control step actually ran
web::LoopTiming timing;        // since the last status broadcast
uint32_t lastTelemetryMs = 0;
uint32_t lastStatusMs = 0;
uint32_t lastRatioCheckMs = 0;
bool settingsDirty = false;    // changed, not yet written to flash
uint32_t settingsChangedMs = 0;
char resetReason[96] = "";      // why the controller last restarted, for the web UI
char crashInfo[256] = "";       // where it crashed (crash_log), for the web UI

// Breadcrumbs: where loop() is, kept in RTC memory that survives a watchdog reset, so the
// web UI can tell where the controller hung (there is no USB while the platform spins).
enum class Stage : uint32_t {
  Setup, Poll, Commands, Sensor, Odometry, Motion, SendTorque, Telemetry, Status, Ratios,
  Settings, Leds, Net, Web, BetweenLoops
};
const char* stageName(Stage s) {
  switch (s) {
    case Stage::Setup: return "setup";
    case Stage::Poll: return "reading the hoverboards";
    case Stage::Commands: return "handling a command";
    case Stage::Sensor: return "reading the angle sensor";
    case Stage::Odometry: return "odometry";
    case Stage::Motion: return "motion control";
    case Stage::SendTorque: return "sending torque";
    case Stage::Telemetry: return "sending telemetry";
    case Stage::Status: return "sending status";
    case Stage::Ratios: return "saving wheel ratios";
    case Stage::Settings: return "saving settings";
    case Stage::Leds: return "LEDs";
    case Stage::Net: return "Wi-Fi";
    case Stage::Web: return "web server";
    case Stage::BetweenLoops: return "between loops (another task)";
  }
  return "?";
}
constexpr uint32_t CRUMB_MAGIC = 0x524F5441;  // "ROTA"
RTC_NOINIT_ATTR uint32_t crumbMagic;
RTC_NOINIT_ATTR uint32_t crumbStage;
RTC_NOINIT_ATTR uint32_t crumbMs;
inline void crumb(Stage s) {
  crumbStage = static_cast<uint32_t>(s);
  crumbMs = millis();
}

double platformPosition() { return odometry.position() - activeSettings.zeroOffset; }

web::View view() {
  return {motion, sensor,   odometry,   boards,     NUM_BOARDS,
          platformPosition(), timing, resetReason, odoEvent, odoEventMs};
}

void odometryEvent(uint32_t now, const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vsnprintf(odoEvent, sizeof(odoEvent), fmt, args);
  va_end(args);
  odoEventMs = now;
  Serial.printf("[odometry] %s\n", odoEvent);
}

const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "power on";
    case ESP_RST_EXT: return "reset pin";
    case ESP_RST_SW: return "restart";
    case ESP_RST_PANIC: return "crash";
    case ESP_RST_INT_WDT: return "interrupt watchdog";
    case ESP_RST_TASK_WDT: return "task watchdog";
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
  odometry.setBandwidth(t.velBandwidthHz);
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
      if (!odometry.ok()) {
        Serial.println("[main] zero: no position (sensor and wheels)");
        break;
      }
      if (!odometry.absolute()) {
        // No angle sensor since power-on: positions are relative, so make this one 0. The
        // stored zero offset is the sensor's and stays as it is.
        const double here = platformPosition();
        odometry.setRelativePosition(odometry.position() - here);
        motion.shiftPosition(here);
        odometryEvent(now, "zero set here (no angle sensor: until the next power-on)");
        break;
      }
      const double oldOffset = activeSettings.zeroOffset;
      // Only the angle within a turn matters; keeping the offset in [0, 360) keeps it small.
      // The platform then reads a whole number of turns, i.e. 0 degrees.
      activeSettings.zeroOffset = util::wrap360(odometry.position());
      motion.shiftPosition(activeSettings.zeroOffset - oldOffset);
      odometry.clearHeadingUncertain();
      Serial.printf("[main] zero set (sensor at %.2f deg)\n", activeSettings.zeroOffset);
      settingsChanged(now);
      break;
    }
    case T::RelearnWheels:
      odometry.resetCalibration();
      savedRatios = WheelRatios{};
      settings::saveWheelRatios(savedRatios);
      odometryEvent(now, "wheel ratios cleared, learning again");
      break;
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

Odometry::Input odometryInput(uint32_t nowMs, float dt) {
  Odometry::Input in;
  in.nowMs = nowMs;
  in.dt = dt;
  in.sensorOk = sensor.ok();
  in.sensorPos = sensor.position();
  in.sensorVel = sensor.velocity();
  const uint32_t nowUs = micros();
  for (size_t b = 0; b < NUM_BOARDS; b++) {
    const Hoverboard& hb = *boards[b];
    const uint32_t ageUs = hb.feedbackAgeUs(nowUs);
    const bool valid = hb.wheelCountsValid(nowMs) && ageUs <= config::ODO_WHEEL_MAX_AGE_MS * 1000UL;
    for (uint8_t side = 0; side < 2; side++) {
      Odometry::WheelInput& w = in.wheels[2 * b + side];
      w.valid = valid;
      w.count = hb.wheelCount(static_cast<Hoverboard::Side>(side));
      w.ageS = ageUs / 1e6f;
      w.timed = hb.wheelsTimed();
      if (w.timed) w.frac = hb.wheelFraction(static_cast<Hoverboard::Side>(side), nowUs);
    }
  }
  return in;
}

// Apply what the odometry found: corrections go into the zero offset (saved like a manual
// zero), and every change is reported.
void applyOdometry(uint32_t now) {
  static Odometry::Source lastSource = Odometry::Source::None;
  static uint32_t lastSlips = 0;
  static uint32_t lastBlocked = 0;
  static uint32_t lastWheelSlips[Odometry::NUM_WHEELS] = {};
  static const char* const wheelNames[Odometry::NUM_WHEELS] = {"HB1 left", "HB1 right",
                                                               "HB2 left", "HB2 right"};

  const double correction = odometry.takeOffsetCorrection();
  if (correction != 0.0) {
    // Not wrapped to [0, 360): the position must stay continuous for the motion control.
    activeSettings.zeroOffset += correction;
    settingsChanged(now);
  }
  // The angle sensor turned up after running without: the position jumped from relative to
  // absolute. A target stays where it was on the platform.
  const double frameShift = odometry.takeFrameShift();
  if (frameShift != 0.0) {
    motion.shiftPosition(-frameShift);
    odometryEvent(now, "angle sensor found: angles are absolute again");
  }

  if (odometry.sensorSlips() != lastSlips) {
    lastSlips = odometry.sensorSlips();
    odometryEvent(now, "magnet belt slipped %.1f deg, corrected (%lu so far)",
                  odometry.lastCorrection(), (unsigned long)lastSlips);
  }
  if (odometry.blockedEvents() != lastBlocked) {
    lastBlocked = odometry.blockedEvents();
    odometryEvent(now, "wheels turn but the platform doesn't: motors cut");
  }
  for (size_t i = 0; i < Odometry::NUM_WHEELS; i++) {
    const uint32_t slips = odometry.wheel(i).slips;
    if (slips != lastWheelSlips[i]) {
      lastWheelSlips[i] = slips;
      odometryEvent(now, "%s wheel slipped (%lu so far)", wheelNames[i], (unsigned long)slips);
    }
  }
  if (odometry.source() != lastSource) {
    const Odometry::Source from = lastSource;
    lastSource = odometry.source();
    if (lastSource == Odometry::Source::Wheels) {
      odometryEvent(now, "running on the wheels: %s",
                    Odometry::reasonName(odometry.wheelsReason()));
    } else if (lastSource == Odometry::Source::Sensor && from == Odometry::Source::Wheels &&
               frameShift == 0.0) {
      odometryEvent(now, "back on the angle sensor (the wheels were %.1f deg off)",
                    odometry.returnGap());
    } else if (lastSource == Odometry::Source::None && from != Odometry::Source::None) {
      odometryEvent(now, "no position: no angle sensor and no wheel counts");
    }
  }
}

void controlStep(uint32_t nowMs, float dt) {
  crumb(Stage::Sensor);
  sensor.update(nowMs, dt);
  crumb(Stage::Odometry);
  odometry.update(odometryInput(nowMs, dt));
  applyOdometry(nowMs);
  crumb(Stage::Motion);

  const Motion::Input in{nowMs,           dt, platformPosition(), odometry.velocity(),
                         odometry.ok(),   anyBoardConnected(nowMs), odometry.blocked()};
  const bool wasPaused = motion.paused();
  const Motion::Fault before = motion.fault();
  const int16_t torque = motion.update(in);
  if (motion.fault() != before && motion.fault() != Motion::Fault::None) {
    Serial.printf("[main] FAULT: %s\n", Motion::faultName(motion.fault()));
  }
  if (motion.paused() != wasPaused) {
    Serial.println(motion.paused() ? "[main] no hoverboard connected: paused" : "[main] resumed");
  }
  crumb(Stage::SendTorque);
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

// Save learned wheel ratios: right away when a wheel is newly learned, otherwise only when
// they drifted, and not often (flash wear).
void saveWheelRatiosIfDue(uint32_t now) {
  WheelRatios current{};
  bool newlyLearned = false;
  bool drifted = false;
  for (size_t i = 0; i < Odometry::NUM_WHEELS; i++) {
    const Odometry::WheelInfo w = odometry.wheel(i);
    const float saved = savedRatios.ratio[i];
    // A wheel being relearned keeps its stored ratio until it is learned again.
    current.ratio[i] = w.calibrated ? w.ratio : saved;
    if (!w.calibrated) continue;
    if (saved == 0.0f) newlyLearned = true;
    else if (fabsf(w.ratio - saved) > config::ODO_SAVE_CHANGE * fabsf(saved)) drifted = true;
  }
  if (!newlyLearned && !(drifted && now - ratiosSavedMs >= config::ODO_SAVE_INTERVAL_MS)) return;
  ratiosSavedMs = now;
  savedRatios = current;
  Serial.println(settings::saveWheelRatios(current) ? "[main] wheel ratios saved"
                                                    : "[main] wheel ratios save FAILED");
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
  // Never wait for a USB host: with none attached (the platform spins), a debug print must not
  // hold up the control loop.
  Serial.setTxTimeoutMs(0);

  const uint32_t start = millis();
  for (auto* hb : boards) hb->begin(start);
  // Command zero torque right away; the control loop keeps this up until told otherwise.
  for (auto* hb : boards) hb->sendTorque(0);

  const int ledPins[] = {config::HB1_LED, config::HB2_LED};
  status_led::begin(ledPins, NUM_BOARDS);

  const esp_reset_reason_t why = esp_reset_reason();
  snprintf(resetReason, sizeof(resetReason), "%s", resetReasonName(why));
  const bool watchdog = why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
  if (watchdog && crumbMagic == CRUMB_MAGIC && crumbStage <= (uint32_t)Stage::BetweenLoops) {
    snprintf(resetReason, sizeof(resetReason), "%s (last in: %s, at %.1f s)", resetReasonName(why),
             stageName(static_cast<Stage>(crumbStage)), crumbMs / 1000.0);
  }
  crumbMagic = CRUMB_MAGIC;
  crumb(Stage::Setup);
  crash_log::begin();
  crash_log::format(crashInfo, sizeof(crashInfo));
  crash_log::setDetail(0);
  Serial.printf("\n[main] Rotato starting (last reset: %s)\n", resetReason);

  if (!LittleFS.begin(/*formatOnFail=*/false)) {
    Serial.println("[main] LittleFS mount failed - upload the web UI with: pio run -t uploadfs");
  }

  activeSettings = settings::load();
  sensor.begin(config::SENSOR_SDA, config::SENSOR_SCL, config::SENSOR_I2C_HZ);
  sensor.setBandwidth(activeSettings.tuning.velBandwidthHz);
  savedRatios = settings::loadWheelRatios();
  odometry.setRatios(savedRatios.ratio);
  odometry.setBandwidth(activeSettings.tuning.velBandwidthHz);
  // Without the angle sensor the platform reads 0 at power-on.
  odometry.setRelativePosition(activeSettings.zeroOffset);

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

  crumb(Stage::Poll);
  for (auto* hb : boards) hb->poll(now);

  crumb(Stage::Commands);
  Command cmd;
  while (commands::pop(cmd)) handleCommand(cmd, now);

  scheduleControlStep();

  if (web::hasClients()) {
    if (now - lastTelemetryMs >= config::TELEMETRY_INTERVAL_MS) {
      lastTelemetryMs = now;
      crumb(Stage::Telemetry);
      web::sendTelemetry(view(), now);
    }
    if (now - lastStatusMs >= config::STATUS_BROADCAST_INTERVAL_MS) {
      lastStatusMs = now;
      crumb(Stage::Status);
      web::sendStatus(view(), now);
      timing = {};
    }
  }

  if (now - lastRatioCheckMs >= config::STATUS_BROADCAST_INTERVAL_MS) {
    lastRatioCheckMs = now;
    crumb(Stage::Ratios);
    saveWheelRatiosIfDue(now);
  }

  if (settingsDirty && now - settingsChangedMs >= config::SETTINGS_SAVE_DELAY_MS) {
    settingsDirty = false;
    crumb(Stage::Settings);
    Serial.println(settings::save(activeSettings) ? "[main] settings saved"
                                                  : "[main] settings save FAILED");
  }

  crumb(Stage::Leds);
  updateLeds(now);
  crumb(Stage::Net);
  net::loop(now);
  crumb(Stage::Web);
  web::loop();
  crumb(Stage::BetweenLoops);
}
