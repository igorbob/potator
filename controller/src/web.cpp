#include "web.h"

#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ElegantOTA.h>
#include <esp_core_dump.h>

#include <esp_ota_ops.h>

#include "crash_log.h"
#include <esp_partition.h>
#include <LittleFS.h>

#include <algorithm>
#include <atomic>

#include "commands.h"
#include "config.h"
#include "net.h"
#include "secrets.h"
#include "util.h"

namespace web {

namespace {

using util::wrap360;

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Set from the OTA callbacks (async TCP task), read by the message handler (same task).
std::atomic<bool> otaRunning{false};

// Round for JSON output, so 12.34 isn't sent as 12.340000152.
double rounded(double v, int digits) {
  const double f = pow(10.0, digits);
  return round(v * f) / f;
}

void pushCommand(const Command& c) {
  if (!commands::push(c)) Serial.println("[web] command queue full, command dropped");
}

void pushCommand(Command::Type type, float value = 0.0f) {
  Command c{};
  c.type = type;
  c.value = value;
  pushCommand(c);
}

// All listed keys must be finite numbers.
bool hasNumbers(const JsonDocument& doc, std::initializer_list<const char*> keys) {
  for (const char* k : keys) {
    if (!doc[k].is<double>() || !isfinite(doc[k].as<double>())) {
      Serial.printf("[web] field \"%s\" missing or not a number, message ignored\n", k);
      return false;
    }
  }
  return true;
}

// A finite number, clamped to [lo, hi] before the conversion to an unsigned integer.
uint32_t toUnsigned(JsonVariantConst v, uint32_t lo, uint32_t hi) {
  return static_cast<uint32_t>(std::min<double>(std::max<double>(v.as<double>(), lo), hi));
}

void handleTuning(const JsonDocument& doc) {
  if (!hasNumbers(doc, {"kp", "ki", "kd", "ks", "kv", "ka", "ks_blend", "torque_max", "vel_bw", "max_speed",
                        "accel", "brake_decel", "pos_kp", "pos_tol", "trip_speed"})) {
    return;
  }
  Command c{};
  c.type = Command::Type::SetTuning;
  Tuning& t = c.tuning;
  t.kp = doc["kp"];
  t.ki = doc["ki"];
  t.kd = doc["kd"];
  t.ks = doc["ks"];
  t.kv = doc["kv"];
  t.ka = doc["ka"];
  t.ksBlend = doc["ks_blend"];
  t.torqueMax = doc["torque_max"];
  t.velBandwidthHz = doc["vel_bw"];
  t.maxSpeed = doc["max_speed"];
  t.accel = doc["accel"];
  t.brakeDecel = doc["brake_decel"];
  t.posKp = doc["pos_kp"];
  t.posTolerance = doc["pos_tol"];
  t.tripSpeed = doc["trip_speed"];
  pushCommand(c);
}

void handleProgram(const JsonDocument& doc) {
  if (!hasNumbers(doc, {"delay_s", "duration_s", "speed", "cycles"})) return;
  Command c{};
  c.type = Command::Type::SetProgram;
  Program& p = c.program;
  p.delaySeconds = toUnsigned(doc["delay_s"], 0, config::MAX_SPIN_DELAY_S);
  p.durationSeconds = toUnsigned(doc["duration_s"], 1, config::MAX_SPIN_DURATION_S);
  p.speed = doc["speed"];
  p.cycles = toUnsigned(doc["cycles"], 0, config::MAX_SPIN_CYCLES);
  p.autostart = doc["autostart"] | false;
  pushCommand(c);
}

void handleMessage(const uint8_t* data, size_t len) {
  JsonDocument doc;
  const DeserializationError err = deserializeJson(doc, data, len);
  if (err) {
    Serial.printf("[web] bad JSON: %s\n", err.c_str());
    return;
  }

  const char* type = doc["type"] | "";

  // Every message counts as a keep-alive.
  pushCommand(Command::Type::Ping);

  if (strcmp(type, "ping") == 0) {
    // already handled
  } else if (strcmp(type, "stop") == 0) {
    pushCommand(Command::Type::Stop);
  } else if (strcmp(type, "release") == 0) {
    pushCommand(Command::Type::Release);
  } else if (otaRunning) {
    Serial.printf("[web] \"%s\" ignored: OTA update in progress\n", type);
  } else if (strcmp(type, "speed") == 0) {
    if (hasNumbers(doc, {"value"})) pushCommand(Command::Type::SetSpeed, doc["value"].as<float>());
  } else if (strcmp(type, "torque") == 0) {
    if (hasNumbers(doc, {"value"})) pushCommand(Command::Type::SetTorque, doc["value"].as<float>());
  } else if (strcmp(type, "goto") == 0) {
    if (!hasNumbers(doc, {"angle"})) return;
    const char* dir = doc["dir"] | "shortest";
    Command c{};
    c.type = Command::Type::GoToAngle;
    c.value = doc["angle"].as<float>();
    c.direction = strcmp(dir, "pos") == 0   ? Motion::Direction::Positive
                  : strcmp(dir, "neg") == 0 ? Motion::Direction::Negative
                                            : Motion::Direction::Shortest;
    pushCommand(c);
  } else if (strcmp(type, "move") == 0) {
    if (hasNumbers(doc, {"by"})) pushCommand(Command::Type::MoveBy, doc["by"].as<float>());
  } else if (strcmp(type, "zero") == 0) {
    pushCommand(Command::Type::SetZero);
  } else if (strcmp(type, "wheels_relearn") == 0) {
    pushCommand(Command::Type::RelearnWheels);
  } else if (strcmp(type, "tuning") == 0) {
    handleTuning(doc);
  } else if (strcmp(type, "tuning_defaults") == 0) {
    pushCommand(Command::Type::ResetTuning);
  } else if (strcmp(type, "program") == 0) {
    handleProgram(doc);
  } else if (strcmp(type, "program_start") == 0) {
    pushCommand(Command::Type::StartProgram);
  } else if (strcmp(type, "spin_now") == 0) {
    pushCommand(Command::Type::StartSpinNow);
  } else {
    Serial.printf("[web] unknown message type \"%s\"\n", type);
  }
}

void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg,
               uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("[web] client #%u connected from %s\n", client->id(),
                    client->remoteIP().toString().c_str());
      pushCommand(Command::Type::SendFullState);
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("[web] client #%u disconnected\n", client->id());
      break;
    case WS_EVT_DATA: {
      auto* info = static_cast<AwsFrameInfo*>(arg);
      // Only single-frame text messages; ours are tiny.
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        handleMessage(data, len);
      }
      break;
    }
    default:
      break;
  }
}

void sendJson(const JsonDocument& doc) {
  String out;
  serializeJson(doc, out);
  ws.textAll(out);
}

}  // namespace

void begin() {
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.onNotFound([](AsyncWebServerRequest* req) {
    if (!LittleFS.exists("/index.html")) {
      req->send(404, "text/plain",
                "Web UI not found on the filesystem.\n"
                "Upload it with: pio run -t uploadfs (or via /update, filesystem mode).");
      return;
    }
    req->send(404, "text/plain", "Not found");
  });

  // Last crash (watchdog or panic), from the core dump the ESP-IDF keeps in flash: summary as
  // text, and the raw dump for esp-coredump. There is no USB while the platform spins.
  server.on("/crash", HTTP_GET, [](AsyncWebServerRequest* req) {
    // Our own record first (crash_log.h): it is there even when the core dump is not.
    static char rec[256];
    crash_log::format(rec, sizeof(rec));
    static char sha[65];
    esp_ota_get_app_elf_sha256(sha, sizeof(sha));
    String head = String("last crash: ") + rec + "\nrunning firmware elf sha256: " + sha + "\n";
    if (esp_core_dump_image_check() != ESP_OK) {
      req->send(200, "text/plain", head + "no core dump stored\n");
      return;
    }
    static esp_core_dump_summary_t sum;  // ~200 bytes; not on the async task's stack
    if (esp_core_dump_get_summary(&sum) != ESP_OK) {
      req->send(500, "text/plain", "core dump stored, but its summary could not be read\n");
      return;
    }
    String out = head;
    out.reserve(768);
    out += "core dump task: ";
    out += sum.exc_task;
    out += "\npc: 0x" + String(sum.exc_pc, HEX);
    out += "\ncause: " + String(sum.ex_info.exc_cause);
    out += "\nbacktrace:";
    for (uint32_t i = 0; i < sum.exc_bt_info.depth && i < 16; i++) {
      out += " 0x" + String(sum.exc_bt_info.bt[i], HEX);
    }
    if (sum.exc_bt_info.corrupted) out += " (corrupted)";
    out += "\nelf sha256: ";
    out += reinterpret_cast<const char*>(sum.app_elf_sha256);
    out += "\n";
    req->send(200, "text/plain", out);
  });
  server.on("/coredump", HTTP_GET, [](AsyncWebServerRequest* req) {
    size_t addr = 0, size = 0;
    const esp_partition_t* part =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, nullptr);
    if (part == nullptr || esp_core_dump_image_get(&addr, &size) != ESP_OK) {
      req->send(404, "text/plain", "no core dump stored\n");
      return;
    }
    const size_t offset = addr - part->address;
    AsyncWebServerResponse* res = req->beginResponse(
        "application/octet-stream", size,
        [part, offset, size](uint8_t* buf, size_t maxLen, size_t index) -> size_t {
          const size_t n = std::min(maxLen, size - index);
          if (n == 0 || esp_partition_read(part, offset + index, buf, n) != ESP_OK) return 0;
          return n;
        });
    req->send(res);
  });

  if (strlen(OTA_USER) > 0) ElegantOTA.setAuth(OTA_USER, OTA_PASSWORD);
  ElegantOTA.onStart([]() {
    // Never update while the platform is moving, and don't let it start during the update.
    otaRunning = true;
    pushCommand(Command::Type::Release);
    Serial.println("[web] OTA update started, motors released");
  });
  ElegantOTA.onEnd([](bool success) {
    otaRunning = false;  // on success the device reboots right after
    Serial.printf("[web] OTA update %s\n", success ? "finished" : "FAILED");
  });
  ElegantOTA.begin(&server);

  server.begin();
}

void loop() {
  ElegantOTA.loop();
  // Drop clients that went away, now and then: it takes the websocket's client lock, which
  // the network task needs too, so not on every pass of the loop.
  static uint32_t lastCleanupMs = 0;
  const uint32_t now = millis();
  if (now - lastCleanupMs >= 1000) {
    lastCleanupMs = now;
    ws.cleanupClients();
  }
}

bool hasClients() { return ws.count() > 0; }

void sendTelemetry(const View& v, uint32_t now) {
  // Skip a sample rather than pile up messages for a slow client.
  if (!ws.availableForWriteAll()) return;

  const Motion& m = v.motion;
  const SpeedLoop& l = m.speedLoop();

  char target[24] = "null";
  if (m.mode() == Motion::Mode::Angle) snprintf(target, sizeof(target), "%.2f", m.targetPosition());

  char buf[256];
  const int n = snprintf(
      buf, sizeof(buf),
      "{\"type\":\"t\",\"ms\":%lu,\"angle\":%.2f,\"pos\":%.2f,\"target\":%s,\"vel\":%.2f,"
      "\"vref\":%.2f,\"torque\":%d,\"p\":%.1f,\"i\":%.1f,\"d\":%.1f,\"ff\":%.1f,\"ok\":%s}",
      (unsigned long)now, wrap360(v.position), v.position, target, v.odometry.velocity(),
      m.speedRef(), m.torque(), l.pTerm(), l.iTerm(), l.dTerm(), l.ffTerm(),
      v.odometry.ok() ? "true" : "false");
  if (n > 0 && n < (int)sizeof(buf)) ws.textAll(buf, n);
}

void sendStatus(const View& v, uint32_t now) {
  const Motion& m = v.motion;
  JsonDocument doc;
  doc["type"] = "status";
  doc["mode"] = Motion::modeName(m.mode());
  doc["fault"] = Motion::faultName(m.fault());
  doc["released"] = m.released();
  doc["paused"] = m.paused();
  doc["speed_target"] = rounded(m.speedTarget(), 2);
  doc["manual_speed"] = rounded(m.manualSpeed(), 2);
  doc["manual_torque"] = rounded(m.manualTorque(), 1);
  if (m.mode() == Motion::Mode::Angle) {
    doc["target_angle"] = rounded(wrap360(m.targetPosition()), 2);
    doc["at_target"] = m.atTarget();
  }

  JsonObject prog = doc["program"].to<JsonObject>();
  prog["active"] = m.mode() == Motion::Mode::Program;
  prog["phase"] = Motion::phaseName(m.phase());
  prog["remaining_s"] = m.phaseRemainingMs(now) / 1000;
  prog["cycles_done"] = m.completedCycles();

  JsonObject sensor = doc["sensor"].to<JsonObject>();
  sensor["ok"] = v.sensor.ok();
  sensor["magnet"] = AngleSensor::magnetName(v.sensor.magnet());
  sensor["raw"] = v.sensor.raw();
  sensor["read_errors"] = v.sensor.readErrors();
  sensor["glitches"] = v.sensor.glitches();
  sensor["bus_resets"] = v.sensor.busResets();

  JsonArray arr = doc["boards"].to<JsonArray>();
  for (size_t i = 0; i < v.numBoards; i++) {
    const Hoverboard& hb = *v.boards[i];
    const auto& fb = hb.feedback();
    JsonObject o = arr.add<JsonObject>();
    o["name"] = hb.name();
    o["connected"] = hb.connected(now);
    o["baud"] = hb.baud();
    o["speed_l"] = fb.speedL;
    o["speed_r"] = fb.speedR;
    o["voltage"] = rounded(fb.batVoltage / 100.0, 2);
    o["temp"] = rounded(fb.boardTemp / 10.0, 1);
    o["bad_frames"] = hb.badFrames();
    o["rx_resets"] = hb.rxResets();
    o["extended"] = fb.extended;
    if (fb.extended) {
      o["current_l"] = rounded(fb.currL / 100.0, 2);
      o["current_r"] = rounded(fb.currR / 100.0, 2);
      o["err_l"] = fb.errL;
      o["err_r"] = fb.errR;
      o["enabled"] = fb.motorsEnabled;
      o["cmd_timeout"] = fb.commandTimeout;
      o["hall_errors"] = fb.hallErrors;
      o["edge_times"] = fb.edgeTimes;
      if (fb.edgeTimes) o["tick_hz"] = static_cast<int>(lroundf(hb.tickRate()));
    }
  }

  const Odometry& odo = v.odometry;
  JsonObject pos = doc["position"].to<JsonObject>();
  pos["source"] = Odometry::sourceName(odo.source());
  pos["reason"] = Odometry::reasonName(odo.wheelsReason());
  pos["relative"] = !odo.absolute();
  pos["heading_uncertain"] = odo.headingUncertain();
  pos["belt_slips"] = odo.sensorSlips();
  pos["last_correction"] = rounded(odo.lastCorrection(), 2);
  pos["blocked"] = odo.blocked();
  pos["blocked_events"] = odo.blockedEvents();
  pos["wheel_speed"] = rounded(odo.wheelVelocity(), 2);
  pos["wheels_timed"] = odo.timed();
  if (v.odoEvent[0] != '\0') {
    pos["event"] = v.odoEvent;
    pos["event_age_s"] = (now - v.odoEventMs) / 1000;
  }
  JsonArray wheels = pos["wheels"].to<JsonArray>();
  for (size_t i = 0; i < Odometry::NUM_WHEELS; i++) {
    const Odometry::WheelInfo w = odo.wheel(i);
    JsonObject o = wheels.add<JsonObject>();
    o["active"] = w.active;
    o["calibrated"] = w.calibrated;
    o["nominal"] = w.nominal;
    o["ratio"] = rounded(w.ratio, 4);
    o["learned"] = rounded(std::min(1.0f, w.learnedDeg / config::ODO_CALIBRATED_DEG), 2);
    o["deviation"] = rounded(w.deviation, 2);
    o["slips"] = w.slips;
  }

  JsonObject timing = doc["loop"].to<JsonObject>();
  timing["max_gap_ms"] = rounded(v.timing.maxStepGapUs / 1000.0, 1);
  timing["late_steps"] = v.timing.lateSteps;

  doc["uptime_s"] = now / 1000;
  doc["reset_reason"] = v.resetReason;
  if (crash_log::valid()) doc["crash"] = true;
  doc["wifi"] = net::stateName();
  doc["rssi"] = net::rssi();
  sendJson(doc);
}

void sendSettings(const Settings& s) {
  JsonDocument doc;
  doc["type"] = "settings";

  const Tuning& t = s.tuning;
  JsonObject tu = doc["tuning"].to<JsonObject>();
  tu["kp"] = rounded(t.kp, 4);
  tu["ki"] = rounded(t.ki, 4);
  tu["kd"] = rounded(t.kd, 4);
  tu["ks"] = rounded(t.ks, 2);
  tu["kv"] = rounded(t.kv, 4);
  tu["ka"] = rounded(t.ka, 4);
  tu["ks_blend"] = rounded(t.ksBlend, 2);
  tu["torque_max"] = rounded(t.torqueMax, 1);
  tu["vel_bw"] = rounded(t.velBandwidthHz, 2);
  tu["max_speed"] = rounded(t.maxSpeed, 2);
  tu["accel"] = rounded(t.accel, 2);
  tu["brake_decel"] = rounded(t.brakeDecel, 2);
  tu["pos_kp"] = rounded(t.posKp, 3);
  tu["pos_tol"] = rounded(t.posTolerance, 3);
  tu["trip_speed"] = rounded(t.tripSpeed, 1);

  const Program& p = s.program;
  JsonObject pr = doc["program"].to<JsonObject>();
  pr["delay_s"] = p.delaySeconds;
  pr["duration_s"] = p.durationSeconds;
  pr["speed"] = rounded(p.speed, 2);
  pr["cycles"] = p.cycles;
  pr["autostart"] = p.autostart;

  JsonObject lim = doc["limits"].to<JsonObject>();
  lim["torque"] = config::TORQUE_LIMIT;
  lim["speed"] = config::SPEED_LIMIT_DPS;
  lim["accel"] = config::ACCEL_LIMIT_DPS2;
  lim["vel_bw"] = config::SENSOR_MAX_BANDWIDTH_HZ;

  sendJson(doc);
}

}  // namespace web
