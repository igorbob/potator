// ROTO TOTO

#include <Arduino.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#define ELEGANTOTA_USE_ASYNC_WEBSERVER 1
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <AS5600.h>
#include <Wire.h>


// ------------------ CONFIG ------------------
#define HOVER_SERIAL_BAUD   460800
#define SERIAL_BAUD         115200
#define START_FRAME         0xABCD
#define TIME_SEND_US        2000
#define TIME_SEND_WS        50
#define RAMP_DURATION_MS    6500
#define POWER_PULSE_MS      200

#define HB_1_TX   9
#define HB_1_RX   10
#define HB_1_LED  11

#define HB_2_TX   6
#define HB_2_RX   5
#define HB_2_LED  4

#define ROT_SENSOR_SDA 13
#define ROT_SENSOR_SCL 12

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

struct Telemetry {
  uint32_t t;
  uint16_t angle;
  uint16_t velocity;

  int16_t b0_sr;
  int16_t b0_sl;
  uint16_t b0_volt;
  uint16_t b0_temp;

  int16_t b1_sr;
  int16_t b1_sl;
  uint16_t b1_volt;
  uint16_t b1_temp;
};

// ------------------ GLOBAL STATE ------------------
Preferences preferences;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
AS5600 as5600;

int manual_target_speed = 0;

unsigned long time_to_send_us = 0;
unsigned long time_to_send_ws = 0;
unsigned long time_last_contact = 0;

// Hoverboard setup
Hoverboard boards[] = {
  { Serial1, {}, {}, 0, 0, 0, HB_1_LED },
  { Serial2, {}, {}, 0, 0, 0, HB_2_LED }
};
const int NUM_BOARDS = sizeof(boards) / sizeof(boards[0]);

// ------------------ PID TUNING PARAMETERS ------------------
// You will need to tweak these! Start with Ki and Kd at 0.

float VELOCITY_FILTER = 0.25;
int16_t TORQUE_MAX = 50;
int16_t VELOCITY_MAX = 1500; // ticks/sec safety cap — tune this first

float Kp = 0.4;   // Proportional gain: How aggressively to react to speed errors
float Ki = 0.15;  // Integral gain: How hard to push to overcome friction over time
float Kd = 0.01;  // Derivative gain: Acts like a dampener to prevent overshooting

int16_t consecutive_zeros = 0;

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

// ------------------ WEBSOCKET ------------------
void notifyClients(const String& msg) {
  ws.textAll(msg);
}

void handleWebSocketMessage(void *arg, uint8_t *data, size_t len) {
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
    String message((char*)data, len);

    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, message);
    if (error) {
      Serial.printf("JSON parse error: %s\n", error.c_str());
      return;
    }

    int msg_type = doc["msg"];
    switch (msg_type) {
      case 4:
        manual_target_speed = doc["speed"];
        // if (manual_target_speed > 4) manual_target_speed += 100;
        break;
      case 5: // emergency stop
        manual_target_speed = 0;
        break;
      case 6: // PID Tuding
        if (doc["vel_filter"].is<float>())   VELOCITY_FILTER = doc["vel_filter"].as<float>();
        if (doc["torque_max"].is<int16_t>()) TORQUE_MAX      = doc["torque_max"].as<int16_t>();
        if (doc["vel_max"].is<int16_t>())    VELOCITY_MAX    = doc["vel_max"].as<int16_t>();
        if (doc["kp"].is<float>())           Kp              = doc["kp"].as<float>();
        if (doc["ki"].is<float>())           Ki              = doc["ki"].as<float>();
        if (doc["kd"].is<float>())           Kd              = doc["kd"].as<float>();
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

void receive_from_hoverboard(Hoverboard *hb) {
  byte incoming;
  uint16_t bufStartFrame;
  byte *p;

  int bytesRead = 0;

  while (hb->port.available()  && bytesRead <32) {
    bytesRead++;

    incoming = hb->port.read();
    bufStartFrame = ((uint16_t)(incoming) << 8) | hb->incomingPrev;
  
    if (bufStartFrame == START_FRAME) {
      p = (byte*)&hb->newFeedback;
      *p++ = hb->incomingPrev;
      *p++ = incoming;
      hb->idx = 2;
    } else if (hb->idx >= 2 && hb->idx < sizeof(SerialFeedback)) {
      p = (byte*)&hb->newFeedback + hb->idx;
      *p = incoming;
      hb->idx++;
    }

    if (hb->idx == sizeof(SerialFeedback)) {
      uint16_t checksum = hb->newFeedback.start ^ hb->newFeedback.cmd1 ^ hb->newFeedback.cmd2 ^
                          hb->newFeedback.speedR_meas ^ hb->newFeedback.speedL_meas ^
                          hb->newFeedback.batVoltage ^ hb->newFeedback.boardTemp ^ hb->newFeedback.cmdLed;

      if (hb->newFeedback.start == START_FRAME && checksum == hb->newFeedback.checksum) {
        memcpy(&hb->feedback, &hb->newFeedback, sizeof(SerialFeedback));
        hb->last_received = millis();
      }
      hb->idx = 0;
    }
  
    hb->incomingPrev = incoming;
  }
}



// PID State variables
float last_velocity = 0.0;
float current_velocity = 0.0; 
int16_t last_angle = 0;
unsigned long last_pid_time = 0;
float integral_error = 0;

// ------------------ LOOP HELPERS ------------------
void updateDriveLogic() {
  unsigned long now_us = micros();
  
  if (now_us >= time_to_send_us) {
    time_to_send_us += 2000; 

    // --- 1. CALCULATE VELOCITY FROM AS5600 ---
    int16_t current_angle = as5600.readAngle();

    float dt = (now_us - last_pid_time) / 1000000.0;
    if (dt <= 0) dt = 0.002; 

    int16_t delta_angle = current_angle - last_angle;    
    if (delta_angle > 2048)  delta_angle -= 4096;
    if (delta_angle < -2048) delta_angle += 4096;

    float raw_velocity = (float)delta_angle / dt; 

    if (delta_angle == 0) {
      consecutive_zeros++; // Encoder didn't move this frame
    } else {
      consecutive_zeros = 0; // Reset immediately if we see movement
    }

    if (consecutive_zeros > 3 && abs(manual_target_speed) > 100) {
      raw_velocity = last_velocity; // Hold the last known true speed
    } else {
      raw_velocity = (float)delta_angle / dt; // Calculate speed normally
    }

    if (abs(raw_velocity - last_velocity) > 3000) { 
      raw_velocity = last_velocity;
    }

    current_velocity = VELOCITY_FILTER * raw_velocity + (1.0 - VELOCITY_FILTER) * last_velocity;

    last_angle = current_angle;
    last_pid_time = now_us;

    // --- 2. THE PID CONTROL LOOP ---
    float error = manual_target_speed - current_velocity;
    
    // Proportional Term
    float p_term = Kp * error;

    // Integral Term (with Anti-Windup / clamping)
    integral_error += error * dt; 
    float max_integral = TORQUE_MAX / (Ki > 0 ? Ki : 0.001);   
    integral_error = constrain(integral_error, -max_integral, max_integral);
    float i_term = Ki * integral_error;

    // Derivative Term
    float d_term = -Kd * ((current_velocity - last_velocity) / dt); 
    last_velocity = current_velocity;

    float torque_output = p_term + i_term + d_term;

    int16_t final_torque = (int16_t)constrain(torque_output, -TORQUE_MAX, TORQUE_MAX);

    if (manual_target_speed == 0) {
      final_torque = 0;
      integral_error = 0;
      last_velocity = 0;
    }

    if (abs(current_velocity) > VELOCITY_MAX) {
      final_torque = 0;
      integral_error = 0;
      last_velocity = 0;
    }

    send_to_hoverboard(boards[0].port, final_torque);
    send_to_hoverboard(boards[1].port, final_torque);
  }
}

void sendWebSocketTelemetry(unsigned long time_now) {
  if (time_now >= time_to_send_ws) {
    time_to_send_ws += TIME_SEND_WS;
    Telemetry msg;

    msg.t = time_now;
    msg.angle = last_angle; // ✅ Reads the global variable updated by the PID loop
    msg.velocity = (int16_t)constrain(current_velocity, -32768, 32767);

    msg.b0_sr = boards[0].feedback.speedR_meas;
    msg.b0_sl = boards[0].feedback.speedL_meas;
    msg.b0_volt = boards[0].feedback.batVoltage;
    msg.b0_temp = boards[0].feedback.boardTemp;

    msg.b1_sr = boards[1].feedback.speedR_meas;
    msg.b1_sl = boards[1].feedback.speedL_meas;
    msg.b1_volt = boards[1].feedback.batVoltage;
    msg.b1_temp = boards[1].feedback.boardTemp;

    ws.binaryAll((uint8_t*)&msg, sizeof(msg));
  }
}



// ------------------ MAIN ------------------
void setup() {
  boards[0].port.begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB_1_RX, HB_1_TX);
  boards[1].port.begin(HOVER_SERIAL_BAUD, SERIAL_8N1, HB_2_RX, HB_2_TX);
  
  Serial.begin(SERIAL_BAUD);

  Wire.begin(ROT_SENSOR_SDA, ROT_SENSOR_SCL);
  Wire.setClock(400000);
  // Wire.setTimeOut(0);

  
  for (int i = 0; i < 30; i++) {
    send_to_hoverboard(boards[0].port, 0);
    send_to_hoverboard(boards[1].port, 0);
    delay(100);
  }
  
  for (int i = 0; i < NUM_BOARDS; i++) {
    pinMode(boards[i].ledPin, OUTPUT);
    digitalWrite(boards[i].ledPin, LOW);
  }
  
  as5600.begin();
  neopixelWrite(RGB_BUILTIN, 0, 0, 50);

  initFS();
  initWiFi();
  initWebSocket();

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(LittleFS, "/index.html", "text/html; charset=utf-8");
  });
  server.serveStatic("/", LittleFS, "/");

  server.begin();

  time_to_send_ws = millis();
  time_to_send_us = last_pid_time = micros();

  neopixelWrite(RGB_BUILTIN, 0, 50, 0);
}

void loop() {
  unsigned long now = millis();

  receive_from_hoverboard(&boards[0]);
  receive_from_hoverboard(&boards[1]);
  
  updateConnectionLEDs(now);
  updateDriveLogic();
  sendWebSocketTelemetry(now);
}
