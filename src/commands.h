#pragma once

#include <Arduino.h>

#include "settings.h"

// Requests coming from the web side (which runs on the async TCP task). They are queued
// and applied by the main loop, so all motion state is only ever touched from one task.
struct Command {
  enum class Type : uint8_t {
    Ping,            // client keep-alive (manual-mode watchdog)
    EmergencyStop,
    SetModeAuto,
    SetModeManual,
    SetManualSpeed,  // value = speed (already mapped from the slider)
    SetSettings,     // settings
    StartSpinNow,
    RestartProgram,
    SendFullState,   // a client connected and wants settings + status
  };

  Type type;
  int32_t value;
  SpinSettings settings;
};

namespace commands {

void begin();

// Safe to call from any task. Returns false if the queue is full.
bool push(const Command& cmd);

// Main loop only.
bool pop(Command& cmd);

}  // namespace commands
