#pragma once

#include <Arduino.h>

#include "angle_sensor.h"
#include "hoverboard.h"
#include "motion.h"
#include "settings.h"

// HTTP server: static web UI from LittleFS, a WebSocket at /ws for control and
// telemetry, and ElegantOTA at /update.
//
// Client -> device (JSON text frames). Angles in degrees, speeds in deg/s.
//   {"type":"ping"}
//   {"type":"stop"}                                brake to standstill, then release
//   {"type":"release"}                             cut torque now (coast)
//   {"type":"speed","value":dps}                   speed mode
//   {"type":"torque","value":n}                    open-loop torque mode
//   {"type":"goto","angle":a,"dir":"shortest"|"pos"|"neg"}
//   {"type":"move","by":deg}                       relative angle move
//   {"type":"zero"}                                the current angle becomes 0
//   {"type":"tuning","kp":..,"ki":..,"kd":..,"ks":..,"kv":..,"torque_max":..,"vel_bw":..,
//            "max_speed":..,"accel":..,"brake_decel":..,"pos_kp":..,"pos_tol":..,"trip_speed":..}
//   {"type":"tuning_defaults"}
//   {"type":"program","delay_s":s,"duration_s":s,"speed":dps,"cycles":n,"autostart":bool}
//   {"type":"program_start"}                       run the program from the start
//   {"type":"spin_now"}                            run the program, skipping the wait
//
// Device -> client:
//   {"type":"t", ...}         telemetry for the live chart, every TELEMETRY_INTERVAL_MS
//   {"type":"status", ...}    every STATUS_BROADCAST_INTERVAL_MS
//   {"type":"settings", ...}  on connect and after a change
namespace web {

struct View {
  const Motion& motion;
  const AngleSensor& sensor;
  Hoverboard* const* boards;
  size_t numBoards;
  double position;  // deg, zero offset applied
};

void begin();
void loop();

bool hasClients();
void sendTelemetry(const View& v, uint32_t now);
void sendStatus(const View& v, uint32_t now);
void sendSettings(const Settings& s);

}  // namespace web
