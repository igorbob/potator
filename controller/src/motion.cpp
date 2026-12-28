#include "motion.h"

#include <math.h>

#include <algorithm>

#include "config.h"
#include "util.h"

using util::clampf;
using util::wrap360;

void Motion::begin(const Tuning& tuning, const Program& program, uint32_t now) {
  tuning_ = tuning;
  program_ = program;
  lastContactMs_ = now;
  if (program_.autostart) startProgram(now);
  else enterMode(Mode::Idle);
}

void Motion::enterMode(Mode m) {
  if (m != mode_) {
    // Closed-loop modes hand over the running setpoint, so switching between them is smooth.
    if (m == Mode::Idle || m == Mode::Torque) {
      speedLoop_.reset();
      speedRef_ = 0.0f;
    }
    settling_ = false;
    released_ = false;
    atTarget_ = false;
  }
  mode_ = m;
}

void Motion::trip(Fault f) {
  fault_ = f;
  enterMode(Mode::Idle);
}

// ---------------------------------------------------------------- commands

void Motion::stop() {
  if (mode_ == Mode::Idle) return;
  if (mode_ == Mode::Torque || !sensorOk_) {
    // Braking needs the sensor; without it the best we can do is let go.
    enterMode(Mode::Idle);
    return;
  }
  enterMode(Mode::Stopping);
}

void Motion::release() { enterMode(Mode::Idle); }

bool Motion::setSpeed(float dps, uint32_t now) {
  if (!isfinite(dps)) return false;
  fault_ = Fault::None;
  manualSpeed_ = clampf(dps, -tuning_.maxSpeed, tuning_.maxSpeed);
  lastContactMs_ = now;
  enterMode(Mode::Speed);
  return true;
}

bool Motion::setTorque(float torque, uint32_t now) {
  if (!isfinite(torque)) return false;
  fault_ = Fault::None;
  manualTorque_ = clampf(torque, -tuning_.torqueMax, tuning_.torqueMax);
  lastContactMs_ = now;
  enterMode(Mode::Torque);
  return true;
}

void Motion::startMove(double target) {
  fault_ = Fault::None;
  targetPos_ = target;
  enterMode(Mode::Angle);
  // Also when already in angle mode: a new target must be driven to.
  atTarget_ = false;
  released_ = false;
}

bool Motion::goToAngle(float angle, Direction dir) {
  if (!sensorOk_ || !isfinite(angle)) return false;
  double delta = wrap360(angle) - wrap360(position_);  // (-360, 360)
  switch (dir) {
    case Direction::Shortest:
      if (delta > 180) delta -= 360;
      if (delta <= -180) delta += 360;
      break;
    case Direction::Positive:
      if (delta < 0) delta += 360;
      break;
    case Direction::Negative:
      if (delta > 0) delta -= 360;
      break;
  }
  startMove(position_ + delta);
  return true;
}

bool Motion::moveBy(float degrees) {
  if (!sensorOk_ || !isfinite(degrees)) return false;
  // Successive moves add up, even while the previous one is still running.
  startMove((mode_ == Mode::Angle ? targetPos_ : position_) + degrees);
  return true;
}

void Motion::startProgram(uint32_t now) {
  fault_ = Fault::None;
  enterMode(Mode::Program);
  completedCycles_ = 0;
  enterPhase(Phase::Waiting, now);
}

void Motion::startSpinNow(uint32_t now) {
  fault_ = Fault::None;
  if (mode_ != Mode::Program || phase_ == Phase::Done) completedCycles_ = 0;
  enterMode(Mode::Program);
  enterPhase(Phase::Spinning, now);
}

void Motion::shiftPosition(double delta) {
  targetPos_ -= delta;
  position_ -= delta;
}

// ---------------------------------------------------------------- program

void Motion::enterPhase(Phase p, uint32_t now) {
  phase_ = p;
  phaseStartMs_ = now;
}

void Motion::advanceProgram(uint32_t now) {
  const uint32_t elapsed = now - phaseStartMs_;
  switch (phase_) {
    case Phase::Waiting:
      if (elapsed >= program_.delaySeconds * 1000UL) enterPhase(Phase::Spinning, now);
      break;
    case Phase::Spinning:
      if (elapsed >= program_.durationSeconds * 1000UL) {
        completedCycles_++;
        const bool finished = program_.cycles != 0 && completedCycles_ >= program_.cycles;
        enterPhase(finished ? Phase::Done : Phase::Waiting, now);
      }
      break;
    case Phase::Done:
      break;
  }
}

uint32_t Motion::phaseRemainingMs(uint32_t now) const {
  if (mode_ != Mode::Program) return 0;
  uint32_t total = 0;
  if (phase_ == Phase::Waiting) total = program_.delaySeconds * 1000UL;
  else if (phase_ == Phase::Spinning) total = program_.durationSeconds * 1000UL;
  const uint32_t elapsed = now - phaseStartMs_;
  return elapsed >= total ? 0 : total - elapsed;
}

// ---------------------------------------------------------------- control step

int16_t Motion::runSpeed(const Input& in, float target, float accel, float decel) {
  speedTarget_ = target;

  if (target != 0.0f) {
    released_ = false;
    settling_ = false;
  } else if (released_) {
    // Parked: nothing to do, and no sensor needed.
    speedRef_ = 0.0f;
    return 0;
  }

  if (!in.sensorOk) {
    trip(Fault::Sensor);
    return 0;
  }

  const float before = speedRef_;
  speedRef_ = slew(speedRef_, target, accel, decel, in.dt);
  const float aRef = in.dt > 0 ? (speedRef_ - before) / in.dt : 0.0f;

  // Once the setpoint is 0 and the platform has settled, let go instead of fighting noise.
  if (target == 0.0f && speedRef_ == 0.0f) {
    if (fabsf(in.velocity) < config::STOPPED_DPS) {
      if (!settling_) {
        settling_ = true;
        settlingSinceMs_ = in.nowMs;
      } else if (in.nowMs - settlingSinceMs_ >= config::STOP_SETTLE_MS) {
        released_ = true;
        speedLoop_.reset();
        return 0;
      }
    } else {
      settling_ = false;
    }
  }

  return speedLoop_.update(speedRef_, in.velocity, in.dt, tuning_, aRef);
}

int16_t Motion::runAngle(const Input& in) {
  if (!in.sensorOk) {
    trip(Fault::Sensor);
    return 0;
  }

  const float err = (float)(targetPos_ - in.position);
  const float dist = fabsf(err);

  if (atTarget_) {
    // Holding: stay released unless pushed well off the target.
    if (dist <= 2.0f * tuning_.posTolerance) {
      speedRef_ = 0.0f;
      speedTarget_ = 0.0f;
      return 0;
    }
    atTarget_ = false;
    released_ = false;
  }

  if (dist <= tuning_.posTolerance && fabsf(in.velocity) < config::AT_TARGET_DPS) {
    atTarget_ = true;
    released_ = true;
    speedRef_ = 0.0f;
    speedTarget_ = 0.0f;
    speedLoop_.reset();
    return 0;
  }

  speedTarget_ = dist <= tuning_.posTolerance ? 0.0f : angleProfileSpeed(err, tuning_);
  // The profile already brakes at accel; allow at least that when slowing down.
  const float before = speedRef_;
  speedRef_ = slew(speedRef_, speedTarget_, tuning_.accel,
                   std::max(tuning_.accel, tuning_.brakeDecel), in.dt);
  const float aRef = in.dt > 0 ? (speedRef_ - before) / in.dt : 0.0f;
  return speedLoop_.update(speedRef_, in.velocity, in.dt, tuning_, aRef);
}

void Motion::checkRunaway(const Input& in) {
  if (mode_ == Mode::Idle || !in.sensorOk) {
    opposing_ = false;
    return;
  }

  const float speed = fabsf(in.velocity);
  if (speed > tuning_.tripSpeed) {
    trip(Fault::Overspeed);
    return;
  }

  // Speeding up against the torque we apply: the sensor counts the wrong way round, or
  // someone pushes. Braking (slowing down against the torque) is fine, so the speed is
  // compared with the lowest it has been since it started opposing. The torque must also
  // have opposed the motion for a while: when the speed loop overshoots, the torque reverses
  // briefly while the (lagging) measured speed still rises, which is no runaway.
  if (torque_ != 0 && in.velocity * torque_ < 0 && speed > config::RUNAWAY_MIN_DPS) {
    if (!opposing_) {
      opposing_ = true;
      opposingSinceMs_ = in.nowMs;
      opposingMinSpeed_ = speed;
    } else if (speed > opposingMinSpeed_ + config::RUNAWAY_FAST_SPEEDUP_DPS ||
               (speed > opposingMinSpeed_ + config::RUNAWAY_SPEEDUP_DPS &&
                in.nowMs - opposingSinceMs_ >= config::RUNAWAY_HOLD_MS)) {
      trip(Fault::Direction);
    } else {
      opposingMinSpeed_ = std::min(opposingMinSpeed_, speed);
    }
  } else {
    opposing_ = false;
  }
}

int16_t Motion::update(const Input& in) {
  position_ = in.position;
  sensorOk_ = in.sensorOk;

  if ((mode_ == Mode::Speed || mode_ == Mode::Torque) && config::MANUAL_WATCHDOG_MS > 0 &&
      in.nowMs - lastContactMs_ > config::MANUAL_WATCHDOG_MS) {
    stop();
  }

  if (in.blocked && mode_ != Mode::Idle) trip(Fault::Blocked);
  checkRunaway(in);

  int16_t out = 0;
  switch (mode_) {
    case Mode::Idle:
      speedTarget_ = speedRef_ = 0.0f;
      break;

    case Mode::Torque:
      speedTarget_ = speedRef_ = 0.0f;
      out = static_cast<int16_t>(lroundf(clampf(manualTorque_, -tuning_.torqueMax, tuning_.torqueMax)));
      break;

    case Mode::Speed:
      out = runSpeed(in, clampf(manualSpeed_, -tuning_.maxSpeed, tuning_.maxSpeed),
                     tuning_.accel, tuning_.accel);
      break;

    case Mode::Stopping:
      out = runSpeed(in, 0.0f, tuning_.accel, tuning_.brakeDecel);
      if (released_) enterMode(Mode::Idle);
      break;

    case Mode::Angle:
      out = runAngle(in);
      break;

    case Mode::Program: {
      advanceProgram(in.nowMs);
      const float spin = clampf(program_.speed, -tuning_.maxSpeed, tuning_.maxSpeed);
      out = runSpeed(in, phase_ == Phase::Spinning ? spin : 0.0f, tuning_.accel, tuning_.accel);
      break;
    }
  }

  // Nobody to drive: send nothing and keep the loop from winding up. The setpoint follows
  // the measured speed, so the ramp continues from there when a board comes back. (A zero
  // setpoint stays zero, so stopping and parking still settle on sensor noise.)
  paused_ = !in.boardConnected && mode_ != Mode::Idle;
  if (paused_) {
    out = 0;
    speedLoop_.reset();
    if (speedRef_ != 0.0f) {
      speedRef_ = in.sensorOk ? clampf(in.velocity, -tuning_.maxSpeed, tuning_.maxSpeed) : 0.0f;
    }
  }

  // A trip inside a run* helper switches to idle; make sure nothing is sent then.
  if (mode_ == Mode::Idle) out = 0;
  torque_ = out;
  return out;
}

// ---------------------------------------------------------------- names

const char* Motion::modeName(Mode m) {
  switch (m) {
    case Mode::Idle: return "idle";
    case Mode::Stopping: return "stopping";
    case Mode::Speed: return "speed";
    case Mode::Angle: return "angle";
    case Mode::Torque: return "torque";
    case Mode::Program: return "program";
  }
  return "?";
}

const char* Motion::phaseName(Phase p) {
  switch (p) {
    case Phase::Waiting: return "waiting";
    case Phase::Spinning: return "spinning";
    case Phase::Done: return "done";
  }
  return "?";
}

const char* Motion::faultName(Fault f) {
  switch (f) {
    case Fault::None: return "";
    case Fault::Sensor: return "no position: no angle sensor reading and no wheel counts";
    case Fault::Overspeed: return "overspeed";
    case Fault::Direction:
      return "platform sped up against the motors: sensor direction wrong (SENSOR_INVERT), "
             "wheel direction wrong (WHEEL_COUNT_SIGN, without the sensor), or pushed";
    case Fault::Blocked:
      return "wheels turn but the platform doesn't: blocked, or the magnet belt slips completely";
  }
  return "?";
}
