#include "motion.h"

#include <math.h>

#include "config.h"

MotionController::MotionController(const SpinSettings& settings)
    : settings_(settings.sanitized()) {}

void MotionController::begin(uint32_t now) {
  lastUpdateMs_ = now;
  mode_ = Mode::Auto;
  restartProgram(now);
}

void MotionController::setMode(Mode mode, uint32_t now) {
  if (mode == mode_) return;
  mode_ = mode;
  if (mode == Mode::Auto) {
    restartProgram(now);
  } else {
    // Entering manual: start from standstill; the ramp brings the platform down.
    manualSpeed_ = 0;
    lastContactMs_ = now;
  }
}

void MotionController::setManualSpeed(int16_t speed) {
  manualSpeed_ = constrain(speed, (int16_t)-config::MAX_SPEED, config::MAX_SPEED);
}

void MotionController::setSettings(const SpinSettings& settings) {
  // Takes effect immediately; a running phase keeps its start time.
  settings_ = settings.sanitized();
}

void MotionController::restartProgram(uint32_t now) {
  completedCycles_ = 0;
  enterPhase(Phase::Waiting, now);
}

void MotionController::startSpinNow(uint32_t now) {
  if (mode_ != Mode::Auto) return;
  if (phase_ == Phase::Done) completedCycles_ = 0;
  enterPhase(Phase::Spinning, now);
}

void MotionController::emergencyStop() {
  mode_ = Mode::Manual;
  manualSpeed_ = 0;
  target_ = 0;
  rampedSpeed_ = 0.0f;
  output_ = 0;
}

void MotionController::feedWatchdog(uint32_t now) { lastContactMs_ = now; }

void MotionController::enterPhase(Phase p, uint32_t now) {
  phase_ = p;
  phaseStartMs_ = now;
}

void MotionController::runProgram(uint32_t now) {
  const uint32_t elapsed = now - phaseStartMs_;
  switch (phase_) {
    case Phase::Waiting:
      if (elapsed >= settings_.delaySeconds * 1000UL) enterPhase(Phase::Spinning, now);
      break;
    case Phase::Spinning:
      if (elapsed >= settings_.durationSeconds * 1000UL) {
        completedCycles_++;
        const bool finished = settings_.cycles != 0 && completedCycles_ >= settings_.cycles;
        enterPhase(finished ? Phase::Done : Phase::Waiting, now);
      }
      break;
    case Phase::Done:
      break;
  }
  target_ = (phase_ == Phase::Spinning) ? settings_.speed : 0;
}

int16_t MotionController::update(uint32_t now) {
  const uint32_t dt = now - lastUpdateMs_;
  lastUpdateMs_ = now;

  if (mode_ == Mode::Auto) {
    runProgram(now);
  } else {
    if (config::MANUAL_WATCHDOG_MS > 0 && manualSpeed_ != 0 &&
        now - lastContactMs_ > config::MANUAL_WATCHDOG_MS) {
      manualSpeed_ = 0;
    }
    target_ = manualSpeed_;
  }
  target_ = constrain(target_, (int16_t)-config::MAX_SPEED, config::MAX_SPEED);

  // Ramp towards the target at a limited rate.
  const float maxStep = config::RAMP_RATE_PER_S * dt / 1000.0f;
  const float diff = target_ - rampedSpeed_;
  if (fabsf(diff) <= maxStep) {
    rampedSpeed_ = target_;
  } else {
    rampedSpeed_ += diff > 0 ? maxStep : -maxStep;
  }
  output_ = static_cast<int16_t>(lroundf(rampedSpeed_));
  return output_;
}

uint32_t MotionController::phaseRemainingMs(uint32_t now) const {
  if (mode_ != Mode::Auto) return 0;
  uint32_t total = 0;
  if (phase_ == Phase::Waiting) total = settings_.delaySeconds * 1000UL;
  else if (phase_ == Phase::Spinning) total = settings_.durationSeconds * 1000UL;
  const uint32_t elapsed = now - phaseStartMs_;
  return elapsed >= total ? 0 : total - elapsed;
}

const char* MotionController::modeName(Mode m) {
  return m == Mode::Auto ? "auto" : "manual";
}

const char* MotionController::phaseName(Phase p) {
  switch (p) {
    case Phase::Waiting: return "waiting";
    case Phase::Spinning: return "spinning";
    case Phase::Done: return "done";
  }
  return "?";
}
