// ROTO TOTO

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#define ELEGANTOTA_USE_ASYNC_WEBSERVER 1
#include <ElegantOTA.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <Preferences.h>


// ------------------ CONFIG ------------------
#define HOVER_SERIAL_BAUD   115200
#define SERIAL_BAUD         115200
#define START_FRAME         0xABCD
#define TIME_SEND           100
#define TIME_SEND_WS        500
#define RAMP_DURATION_MS    6500
#define POWER_PULSE_MS      200

#define HB_1_TX   9
#define HB_1_RX   10
#define HB_1_LED  11

#define HB_2_TX   6
#define HB_2_RX   5
#define HB_2_LED  4


// ------------------ WIFI CREDENTIALS ------------------
const char* ssid       = "operator network";
const char* password   = "a password";
const char* ap_ssid    = "TEST 4000";
const char* ap_password= "a password";   

// ------------------ DATA STRUCTS ------------------
struct __attribute__((packed)) SerialCommand {
  uint16_t start;
  int16_t  motor_1;
  int16_t  motor_2;
  uint16_t checksum;
};

struct __attribute__((packed)) SerialFeedback {
  uint16_t start;
  int16_t  cmd1;
  int16_t  cmd2;
  int16_t  speedR_meas;
  int16_t  speedL_meas;
  int16_t  batVoltage;
  int16_t  boardTemp;
  uint16_t cmdLed;
  uint16_t checksum;
};

struct Hoverboard {
  HardwareSerial& port;
  SerialFeedback feedback;
  SerialFeedback newFeedback;
  unsigned long last_received;
  byte incomingPrev;
  uint8_t idx;
  int ledPin;
};

// ------------------ GLOBAL STATE ------------------
Preferences preferences;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

unsigned long spin_stop_time = 0;
unsigned long spin_delay = 120;       // seconds
unsigned long spin_duration = 300;    // seconds
unsigned long spin_speed = 300;       // target speed for automatic mode
bool manual_mode = false;
int manual_target_speed = 0;
bool spinning = false;
bool automatic_drive_updated_values = false;
bool ramping_up = false;
unsigned long ramp_start_time = 0;
int target_ramp_speed_during_ramp = 0;
unsigned long spin_phase_start_time = 0;
int spin_count = 0;

unsigned long time_to_send = 0;
unsigned long time_to_send_ws = 0;
unsigned long time_last_contact = 0;

// Hoverboard setup
Hoverboard boards[] = {
  { Serial1, {}, {}, 0, 0, 0, HB_1_LED },
  { Serial2, {}, {}, 0, 0, 0, HB_2_LED }
};
const int NUM_BOARDS = sizeof(boards) / sizeof(boards[0]);

// ------------------ FILESYSTEM ------------------
void initFS() {
  if (!LittleFS.begin()) {
    Serial.println("An error has occurred while mounting LittleFS");
  } else {
    Serial.println("LittleFS mounted successfully");
  }
}

// ------------------ WIFI ------------------
void initWiFi_AP() {
  Serial.println("Setting up AP (Access Point)...");
  WiFi.mode(WIFI_AP);
  IPAddress local_IP(192, 168, 1, 104);
  IPAddress gateway(192, 168, 1, 104);
  IPAddress subnet(255, 255, 255, 0);
  WiFi.softAPConfig(local_IP, gateway, subnet);
  
  if (WiFi.softAP(ap_ssid, ap_password)) {
    Serial.printf("AP Created with SSID: %s\n", ap_ssid);
    Serial.print("AP IP address: ");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("Failed to create AP!");
  }
}

void initWiFi() {
  int attempts = 0;
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi ..");
  
  while (WiFi.status() != WL_CONNECTED) {
    if (attempts > 5) {
      Serial.println("Failed to connect to WiFi after 5 attempts.");
      initWiFi_AP();
      return;
    }
    Serial.print('.');
    attempts++;
    delay(1000);
  }
  Serial.println(WiFi.localIP());
}

// ------------------ SETTINGS ------------------
void loadTimerSettings() {
  // preferences.begin("platform", true);
  // spin_delay   = preferences.getULong("spin_delay", 120);
  // spin_duration= preferences.getULong("spin_duration", 28800);
  // spin_speed   = preferences.getULong("spin_speed_2", 150);
  // preferences.end();
  spin_delay   = 120;
  spin_duration = 28800;
  spin_speed   = 50;
}

void saveTimerSettings() {
  preferences.begin("platform", false);
  preferences.putULong("spin_delay", spin_delay);
  preferences.putULong("spin_duration", spin_duration);
  preferences.putULong("spin_speed_2", spin_speed);
  preferences.end();
  automatic_drive_updated_values = false;
  Serial.println("Timer settings saved.");
}



// ------------------ JSON HELPERS ------------------
String getSliderValues() {
  JsonDocument doc;
  doc["sliderValue1"] = "0"; // replace with actual value if needed
  String json;
  serializeJson(doc, json);
  return json;
}

// ------------------ WEBSOCKET ------------------
void notifyClients(const String& msg) {
  ws.textAll(msg);
}

void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
    String message((char*)data, len);

    DynamicJsonDocument doc(256);
    DeserializationError error = deserializeJson(doc, message);
    if (error) {
      Serial.printf("JSON parse error: %s\n", error.c_str());
      return;
    }

    int msg_type = doc["msg"];
    switch (msg_type) {
      case 0: /* powerOn(); */ break;
      case 1: /* smoke(); */ break;
      case 2: notifyClients(getSliderValues()); break;
      case 3:
        spin_delay  = doc["spin_delay"];
        spin_duration = doc["spin_duration"];
        spin_speed = doc["spin_speed"];
        manual_mode = doc["manual_mode"];
        automatic_drive_updated_values = true;
        break;
      case 4:
        manual_target_speed = doc["speed"];
        if (manual_target_speed > 4) manual_target_speed += 100;
        break;
      case 5:
        manual_mode = true;
        manual_target_speed = 0;
        ramping_up = false;
        spinning = false;
        spin_stop_time = millis();
        Serial.println("EMERGENCY STOP ACTIVATED");
        break;
    }
  }
}

void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client,
             AwsEventType type, void *arg, uint8_t *data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("WebSocket client #%u connected from %s\n", client->id(),
                    client->remoteIP().toString().c_str());
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("WebSocket client #%u disconnected\n", client->id());
      break;
    case WS_EVT_DATA:
      handleWebSocketMessage(arg, data, len);
      break;
    default: break;
  }
}

void initWebSocket() {
  ws.onEvent(onEvent);
  server.addHandler(&ws);
}

// ------------------ HOVERBOARD I/O ------------------
void send_to_hoverboard(HardwareSerial &port, int16_t steer) {
  SerialCommand cmd;
  cmd.start    = START_FRAME;
  cmd.motor_1    = steer;
  cmd.motor_2    = -steer;
  cmd.checksum = cmd.start ^ cmd.motor_1 ^ cmd.motor_2;
  port.write((uint8_t*)&cmd, sizeof(cmd));
}

void updateConnectionLEDs(unsigned long time_now) {
  const unsigned long CONNECTION_TIMEOUT = 500;

  for (int i = 0; i < NUM_BOARDS; i++) {
    if (boards[i].last_received != 0 && (time_now - boards[i].last_received <= CONNECTION_TIMEOUT)) {
      neopixelWrite(RGB_BUILTIN, 0, 50, 50);
      digitalWrite(boards[i].ledPin, HIGH);
    } else {
      neopixelWrite(RGB_BUILTIN, 0, 10, 0);
      digitalWrite(boards[i].ledPin, LOW);
    }
  }
}

void receive_from_hoverboard(Hoverboard &hb) {
  byte incoming;
  uint16_t bufStartFrame;
  byte *p;

  int bytesRead = 0;

  while (hb.port.available()  && bytesRead <32) { // while .. && bytesRead <32)
    bytesRead++;

    incoming = hb.port.read();
    bufStartFrame = ((uint16_t)(incoming) << 8) | hb.incomingPrev;
  
    if (bufStartFrame == START_FRAME) {
      p = (byte*)&hb.newFeedback;
      *p++ = hb.incomingPrev;
      *p++ = incoming;
      hb.idx = 2;
    } else if (hb.idx >= 2 && hb.idx < sizeof(SerialFeedback)) {
      p = (byte*)&hb.newFeedback + hb.idx;
      *p = incoming;
      hb.idx++;
    }

    if (hb.idx == sizeof(SerialFeedback)) {
      uint16_t checksum = hb.newFeedback.start ^ hb.newFeedback.cmd1 ^ hb.newFeedback.cmd2 ^
                          hb.newFeedback.speedR_meas ^ hb.newFeedback.speedL_meas ^
                          hb.newFeedback.batVoltage ^ hb.newFeedback.boardTemp ^ hb.newFeedback.cmdLed;

      if (hb.newFeedback.start == START_FRAME && checksum == hb.newFeedback.checksum) {
        memcpy(&hb.feedback, &hb.newFeedback, sizeof(SerialFeedback));
        hb.last_received = millis();
      }
      hb.idx = 0;
    }
  
    hb.incomingPrev = incoming;
  }
  if (millis() - hb.last_received > 4000 && hb.last_received != 0) {
      // Possibly call powerOn() here if needed
  }
}

// ------------------ LOOP HELPERS ------------------
void updateDriveLogic(unsigned long time_now) {
  static int goal_speed = 0;

  if (false) {
    ramping_up = spinning = false;
    goal_speed = 0;
  } else {
    if (ramping_up) {
      unsigned long elapsed = time_now - ramp_start_time;
      if (elapsed < RAMP_DURATION_MS) {
        goal_speed = (int)(((float)target_ramp_speed_during_ramp * elapsed) / RAMP_DURATION_MS);
      } else {
        goal_speed = target_ramp_speed_during_ramp;
        ramping_up = false;
        if (spinning) spin_phase_start_time = time_now;
      }
    } else if (spinning) {
      if (time_now >= spin_phase_start_time + (spin_duration * 1000)) {
        spinning = false;
        spin_stop_time = time_now;
        goal_speed = 0;
        spin_count++;
      } else {
        goal_speed = target_ramp_speed_during_ramp;
      }
    } else {
      goal_speed = 0;
      if (spin_count < 1 && time_now >= spin_stop_time + (spin_delay * 1000)) {
        spinning = true;
        ramping_up = true;
        ramp_start_time = time_now;
        target_ramp_speed_during_ramp = spin_speed;
      }
    }
  }

  if (automatic_drive_updated_values) saveTimerSettings();

  // Send every TIME_SEND ms
  if (time_now >= time_to_send) {
    time_to_send += TIME_SEND;

    // Serial.print("s");

    send_to_hoverboard(boards[0].port, goal_speed);
    send_to_hoverboard(boards[1].port, goal_speed);
  }

  // Send WebSocket feedback
  if (time_now >= time_to_send_ws) {
    time_to_send_ws += TIME_SEND_WS;
    JsonDocument doc;
    doc["goal_speed_actual"] = goal_speed;
    doc["is_ramping"] = ramping_up;
    doc["is_spinning_auto"] = spinning;
    String json;
    serializeJson(doc, json);
    ws.textAll(json);
    ws.cleanupClients();
  }
}

// ------------------ MAIN ------------------
void setup() {
  boards[0].port.begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB_1_RX, HB_1_TX);
  boards[1].port.begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB_2_RX, HB_2_TX);

  for (int i = 0; i < 30; i++) {
    send_to_hoverboard(boards[0].port, 0);
    send_to_hoverboard(boards[1].port, 0);
    delay(100);
  }

  Serial.begin(SERIAL_BAUD);
  for (int i = 0; i < NUM_BOARDS; i++) {
    pinMode(boards[i].ledPin, OUTPUT);
    digitalWrite(boards[i].ledPin, LOW);
  }

  neopixelWrite(RGB_BUILTIN, 0, 0, 50);

  initFS();
  initWiFi();
  initWebSocket();

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(LittleFS, "/index.html", "text/html");
  });
  server.serveStatic("/", LittleFS, "/");
  ElegantOTA.begin(&server);
  server.begin();

  loadTimerSettings();
  spin_stop_time = millis();
  manual_mode = false;

  time_to_send = time_to_send_ws = millis();

  neopixelWrite(RGB_BUILTIN, 0, 50, 0);
}

void loop() {
  unsigned long now = millis();

  // if (now % 1000 < 100) {
  //   neopixelWrite(RGB_BUILTIN, 50, 0, 0);
  // } else {
  //   neopixelWrite(RGB_BUILTIN, 0, 50, 0);
  // }

  receive_from_hoverboard(boards[0]);
  receive_from_hoverboard(boards[1]);
  
  updateConnectionLEDs(now);
  updateDriveLogic(now);
  ElegantOTA.loop();
}
