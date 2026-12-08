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

// The manual slider is in UI units; the motion controller works in hoverboard units.
int16_t sliderToSpeed(int32_t slider) {
  slider = constrain(slider, 0, (int32_t)config::MANUAL_SLIDER_MAX);
  if (slider <= config::MANUAL_SLIDER_DEADZONE) return 0;
  return static_cast<int16_t>(slider + config::MANUAL_SPEED_OFFSET);
}

int16_t speedToSlider(int16_t speed) {
  if (speed <= 0) return 0;
  return static_cast<int16_t>(max(0, speed - config::MANUAL_SPEED_OFFSET));
}

void push(Command::Type type, int32_t value = 0) {
  Command c{};
  c.type = type;
  c.value = value;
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
    push(Command::Type::EmergencyStop);
  } else if (strcmp(type, "mode") == 0) {
    const char* mode = doc["mode"] | "";
    if (strcmp(mode, "auto") == 0) push(Command::Type::SetModeAuto);
    else if (strcmp(mode, "manual") == 0) push(Command::Type::SetModeManual);
  } else if (strcmp(type, "manual_speed") == 0) {
    push(Command::Type::SetManualSpeed, sliderToSpeed(doc["value"] | 0));
  } else if (strcmp(type, "settings") == 0) {
    if (!doc["spin_delay"].is<uint32_t>() || !doc["spin_duration"].is<uint32_t>() ||
        !doc["spin_speed"].is<int>() || !doc["cycles"].is<uint32_t>()) {
      Serial.println("[web] settings message incomplete, ignored");
      return;
    }
    Command c{};
    c.type = Command::Type::SetSettings;
    c.settings.delaySeconds = doc["spin_delay"];
    c.settings.durationSeconds = doc["spin_duration"];
    c.settings.speed = constrain(doc["spin_speed"].as<int>(), -config::MAX_SPEED, config::MAX_SPEED);
    c.settings.cycles = min<uint32_t>(doc["cycles"].as<uint32_t>(), config::MAX_SPIN_CYCLES);
    commands::push(c);
  } else if (strcmp(type, "start_now") == 0) {
    push(Command::Type::StartSpinNow);
  } else if (strcmp(type, "restart") == 0) {
    push(Command::Type::RestartProgram);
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
    push(Command::Type::EmergencyStop);
    Serial.println("[web] OTA update started, motors stopped");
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

void sendStatus(const MotionController& motion, Hoverboard* const* boards, size_t numBoards,
                uint32_t now) {
  JsonDocument doc;
  doc["type"] = "status";
  doc["mode"] = MotionController::modeName(motion.mode());
  doc["phase"] = MotionController::phaseName(motion.phase());
  doc["remaining_s"] = motion.phaseRemainingMs(now) / 1000;
  doc["cycles_done"] = motion.completedCycles();
  doc["target"] = motion.target();
  doc["output"] = motion.output();
  doc["manual_slider"] = speedToSlider(motion.manualSpeed());
  doc["uptime_s"] = now / 1000;
  doc["wifi"] = net::stateName();
  doc["rssi"] = net::rssi();

  JsonArray arr = doc["boards"].to<JsonArray>();
  for (size_t i = 0; i < numBoards; i++) {
    const Hoverboard& hb = *boards[i];
    const auto& fb = hb.feedback();
    JsonObject o = arr.add<JsonObject>();
    o["name"] = hb.name();
    o["connected"] = hb.connected(now);
    o["speed_l"] = fb.speedL;
    o["speed_r"] = fb.speedR;
    o["voltage"] = fb.batVoltage / 100.0f;
    o["temp"] = fb.boardTemp / 10.0f;
    o["bad_frames"] = hb.badFrames();
  }

  String out;
  serializeJson(doc, out);
  ws.textAll(out);
}

void sendSettings(const SpinSettings& s) {
  JsonDocument doc;
  doc["type"] = "settings";
  doc["spin_delay"] = s.delaySeconds;
  doc["spin_duration"] = s.durationSeconds;
  doc["spin_speed"] = s.speed;
  doc["cycles"] = s.cycles;
  doc["max_speed"] = config::MAX_SPEED;
  doc["manual_slider_max"] = config::MANUAL_SLIDER_MAX;

  String out;
  serializeJson(doc, out);
  ws.textAll(out);
}

}  // namespace web
