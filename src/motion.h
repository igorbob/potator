#pragma once

#include <stdint.h>

#include "settings.h"

// Decides what speed the platform should run at. Pure logic: no I/O, time is passed in,
// so it can be unit tested off-target.
//
// Auto mode runs the spin program:   Waiting --delay--> Spinning --duration--> Waiting ... Done
// Manual mode follows the speed set from the web UI.
// In both modes the commanded speed is ramped at config::RAMP_RATE_PER_S, except for an
// emergency stop which drops to 0 immediately.
class MotionController {
 public:
  enum class Mode : uint8_t { Auto, Manual };
  enum class Phase : uint8_t { Waiting, Spinning, Done };

  explicit MotionController(const SpinSettings& settings);

  // Start in auto mode, beginning with the wait phase.
  void begin(uint32_t now);

  void setMode(Mode mode, uint32_t now);
  void setManualSpeed(int16_t speed);
  void setSettings(const SpinSettings& settings);
  void restartProgram(uint32_t now);  // auto: back to waiting, cycle count reset
  void startSpinNow(uint32_t now);    // auto: skip the remaining wait
  void emergencyStop();               // manual mode, speed 0, no ramp
  void feedWatchdog(uint32_t now);    // a client is alive (manual mode dead-man)

  // Advance the state machine and ramp; returns the speed to send to the hoverboards.
  int16_t update(uint32_t now);

  Mode mode() const { return mode_; }
  Phase phase() const { return phase_; }
  int16_t target() const { return target_; }
  int16_t output() const { return output_; }
  int16_t manualSpeed() const { return manualSpeed_; }
  uint16_t completedCycles() const { return completedCycles_; }
  uint32_t phaseRemainingMs(uint32_t now) const;
  const SpinSettings& settings() const { return settings_; }

  static const char* modeName(Mode m);
  static const char* phaseName(Phase p);

 private:
  void enterPhase(Phase p, uint32_t now);
  void runProgram(uint32_t now);

  SpinSettings settings_;
  Mode mode_ = Mode::Auto;
  Phase phase_ = Phase::Waiting;
  uint32_t phaseStartMs_ = 0;
  uint16_t completedCycles_ = 0;

  int16_t manualSpeed_ = 0;
  uint32_t lastContactMs_ = 0;

  int16_t target_ = 0;
  float rampedSpeed_ = 0.0f;
  int16_t output_ = 0;
  uint32_t lastUpdateMs_ = 0;
};
