#pragma once

#include <Arduino.h>

#include "hoverboard.h"
#include "motion.h"

// HTTP server: static web UI from LittleFS, a WebSocket at /ws for control and
// telemetry, and ElegantOTA at /update.
//
// Client -> device (JSON text frames):
//   {"type":"ping"}
//   {"type":"stop"}                                      emergency stop (switches to manual)
//   {"type":"mode","mode":"auto"|"manual"}
//   {"type":"manual_speed","value":0..MANUAL_SLIDER_MAX}
//   {"type":"settings","spin_delay":s,"spin_duration":s,"spin_speed":n,"cycles":n}
//   {"type":"start_now"}                                 auto: skip the remaining wait
//   {"type":"restart"}                                   auto: restart the program
//
// Device -> client:
//   {"type":"status", ...}    periodically, see sendStatus()
//   {"type":"settings", ...}  on connect and after a change
namespace web {

void begin();
void loop();

bool hasClients();
void sendStatus(const MotionController& motion, Hoverboard* const* boards, size_t numBoards,
                uint32_t now);
void sendSettings(const SpinSettings& s);

}  // namespace web
