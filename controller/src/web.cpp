#include "web.h"

#include <ArduinoJson.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ElegantOTA.h>
#include <LittleFS.h>

#include "commands.h"
#include "config.h"
#include "net.h"
#include "secrets.h"

namespace web {

namespace {

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Round for JSON output, so 12.34 isn't sent as 12.340000152.
double r(double v, int digits) {
  const double f = pow(10.0, digits);
  return round(v * f) / f;
}

double wrap360(double a) {
  a = fmod(a, 360.0);
  return a < 0 ? a + 360.0 : a;
}

void push(Command::Type type, float value = 0.0f) {
  Command c{};
  c.type = type;
  c.value = value;
  commands::push(c);
}

// All listed keys must be numbers.
bool hasNumbers(const JsonDocument& doc, std::initializer_list<const char*> keys) {
  for (const char* k : keys) {
    if (!doc[k].is<float>()) {
      Serial.printf("[web] field \"%s\" missing or not a number, message ignored\n", k);
      return false;
    }
  }
  return true;
}

void handleTuning(const JsonDocument& doc) {
  if (!hasNumbers(doc, {"kp", "ki", "kd", "ks", "kv", "torque_max", "vel_bw", "max_speed",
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
  t.torqueMax = doc["torque_max"];
  t.velBandwidthHz = doc["vel_bw"];
  t.maxSpeed = doc["max_speed"];
  t.accel = doc["accel"];
  t.brakeDecel = doc["brake_decel"];
  t.posKp = doc["pos_kp"];
  t.posTolerance = doc["pos_tol"];
  t.tripSpeed = doc["trip_speed"];
  commands::push(c);
}

void handleProgram(const JsonDocument& doc) {
  if (!hasNumbers(doc, {"delay_s", "duration_s", "speed", "cycles"})) return;
  Command c{};
  c.type = Command::Type::SetProgram;
  Program& p = c.program;
  p.delaySeconds = min<double>(max<double>(doc["delay_s"].as<double>(), 0), config::MAX_SPIN_DELAY_S);
  p.durationSeconds =
      min<double>(max<double>(doc["duration_s"].as<double>(), 1), config::MAX_SPIN_DURATION_S);
  p.speed = doc["speed"];
  p.cycles = min<double>(max<double>(doc["cycles"].as<double>(), 0), config::MAX_SPIN_CYCLES);
  p.autostart = doc["autostart"] | false;
  commands::push(c);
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
  push(Command::Type::Ping);

  if (strcmp(type, "ping") == 0) {
    // already handled
  } else if (strcmp(type, "stop") == 0) {
    push(Command::Type::Stop);
  } else if (strcmp(type, "release") == 0) {
    push(Command::Type::Release);
  } else if (strcmp(type, "speed") == 0) {
    if (hasNumbers(doc, {"value"})) push(Command::Type::SetSpeed, doc["value"].as<float>());
  } else if (strcmp(type, "torque") == 0) {
    if (hasNumbers(doc, {"value"})) push(Command::Type::SetTorque, doc["value"].as<float>());
  } else if (strcmp(type, "goto") == 0) {
    if (!hasNumbers(doc, {"angle"})) return;
    const char* dir = doc["dir"] | "shortest";
    Command c{};
    c.type = Command::Type::GoToAngle;
    c.value = doc["angle"].as<float>();
    c.direction = strcmp(dir, "pos") == 0   ? Motion::Direction::Positive
                  : strcmp(dir, "neg") == 0 ? Motion::Direction::Negative
                                            : Motion::Direction::Shortest;
    commands::push(c);
  } else if (strcmp(type, "move") == 0) {
    if (hasNumbers(doc, {"by"})) push(Command::Type::MoveBy, doc["by"].as<float>());
  } else if (strcmp(type, "zero") == 0) {
    push(Command::Type::SetZero);
  } else if (strcmp(type, "tuning") == 0) {
    handleTuning(doc);
  } else if (strcmp(type, "tuning_defaults") == 0) {
    push(Command::Type::ResetTuning);
  } else if (strcmp(type, "program") == 0) {
    handleProgram(doc);
  } else if (strcmp(type, "program_start") == 0) {
    push(Command::Type::StartProgram);
  } else if (strcmp(type, "spin_now") == 0) {
    push(Command::Type::StartSpinNow);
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
      push(Command::Type::SendFullState);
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

  if (strlen(OTA_USER) > 0) ElegantOTA.setAuth(OTA_USER, OTA_PASSWORD);
  ElegantOTA.onStart([]() {
    // Never update while the platform is moving.
    push(Command::Type::Release);
    Serial.println("[web] OTA update started, motors released");
  });
  ElegantOTA.onEnd([](bool success) {
    Serial.printf("[web] OTA update %s\n", success ? "finished" : "FAILED");
  });
  ElegantOTA.begin(&server);

  server.begin();
}

void loop() {
  ElegantOTA.loop();
  ws.cleanupClients();
}

bool hasClients() { return ws.count() > 0; }

void sendTelemetry(const View& v, uint32_t now) {
  // Skip a sample rather than pile up messages for a slow client.
  if (!ws.availableForWriteAll()) return;

  const Motion& m = v.motion;
  const SpeedLoop& l = m.speedLoop();
  const bool hasTarget = m.mode() == Motion::Mode::Angle;

  char buf[256];
  const int n = snprintf(
      buf, sizeof(buf),
      "{\"type\":\"t\",\"ms\":%lu,\"angle\":%.2f,\"pos\":%.2f,\"target\":%s,\"vel\":%.2f,"
      "\"vref\":%.2f,\"torque\":%d,\"p\":%.1f,\"i\":%.1f,\"d\":%.1f,\"ff\":%.1f,\"ok\":%s}",
      (unsigned long)now, wrap360(v.position), v.position,
      hasTarget ? String(m.targetPosition(), 2).c_str() : "null", v.sensor.velocity(),
      m.speedRef(), m.torque(), l.pTerm(), l.iTerm(), l.dTerm(), l.ffTerm(),
      v.sensor.ok() ? "true" : "false");
  if (n > 0 && n < (int)sizeof(buf)) ws.textAll(buf, n);
}

void sendStatus(const View& v, uint32_t now) {
  const Motion& m = v.motion;
  JsonDocument doc;
  doc["type"] = "status";
  doc["mode"] = Motion::modeName(m.mode());
  doc["fault"] = Motion::faultName(m.fault());
  doc["released"] = m.released();
  doc["speed_target"] = r(m.speedTarget(), 2);
  doc["manual_speed"] = r(m.manualSpeed(), 2);
  doc["manual_torque"] = r(m.manualTorque(), 1);
  if (m.mode() == Motion::Mode::Angle) {
    doc["target_angle"] = r(wrap360(m.targetPosition()), 2);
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
    o["voltage"] = r(fb.batVoltage / 100.0, 2);
    o["temp"] = r(fb.boardTemp / 10.0, 1);
    o["bad_frames"] = hb.badFrames();
  }

  doc["uptime_s"] = now / 1000;
  doc["wifi"] = net::stateName();
  doc["rssi"] = net::rssi();
  sendJson(doc);
}

void sendSettings(const Settings& s) {
  JsonDocument doc;
  doc["type"] = "settings";

  const Tuning& t = s.tuning;
  JsonObject tu = doc["tuning"].to<JsonObject>();
  tu["kp"] = r(t.kp, 4);
  tu["ki"] = r(t.ki, 4);
  tu["kd"] = r(t.kd, 4);
  tu["ks"] = r(t.ks, 2);
  tu["kv"] = r(t.kv, 4);
  tu["torque_max"] = r(t.torqueMax, 1);
  tu["vel_bw"] = r(t.velBandwidthHz, 2);
  tu["max_speed"] = r(t.maxSpeed, 2);
  tu["accel"] = r(t.accel, 2);
  tu["brake_decel"] = r(t.brakeDecel, 2);
  tu["pos_kp"] = r(t.posKp, 3);
  tu["pos_tol"] = r(t.posTolerance, 3);
  tu["trip_speed"] = r(t.tripSpeed, 1);

  const Program& p = s.program;
  JsonObject pr = doc["program"].to<JsonObject>();
  pr["delay_s"] = p.delaySeconds;
  pr["duration_s"] = p.durationSeconds;
  pr["speed"] = r(p.speed, 2);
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
