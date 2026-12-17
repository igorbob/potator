#pragma once

#include <Arduino.h>

#include "motion.h"
#include "settings.h"

// Requests coming from the web side (which runs on the async TCP task). They are queued
// and applied by the main loop, so motion state is only ever touched from one task.
struct Command {
  enum class Type : uint8_t {
    Ping,            // client keep-alive (watchdog for speed and torque mode)
    Stop,            // brake to standstill
    Release,         // cut torque now
    SetSpeed,        // value = deg/s
    SetTorque,       // value = torque units (open loop)
    GoToAngle,       // value = angle in degrees, direction
    MoveBy,          // value = degrees
    SetZero,         // the current angle becomes 0
    RelearnWheels,   // forget the learned wheel ratios
    SetTuning,       // tuning
    ResetTuning,     // back to the defaults
    SetProgram,      // program
    StartProgram,
    StartSpinNow,
    SendFullState,   // a client connected and wants settings + status
  };

  Type type;
  float value;
  Motion::Direction direction;
  Tuning tuning;
  Program program;
};

namespace commands {

void begin();

// Safe to call from any task. Returns false if the queue is full.
bool push(const Command& cmd);

// Main loop only.
bool pop(Command& cmd);

}  // namespace commands
