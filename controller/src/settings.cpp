#include "settings.h"

#include <algorithm>

#include "config.h"
#include "util.h"

using util::clampOr;

// Defaults are the gains of the previous single-file firmware, converted from sensor ticks
// to degrees for a magnet on the platform axis (1 deg = 4096/360 ticks).
Tuning Tuning::defaults() {
  Tuning t;
  t.kp = 4.5f;
  t.ki = 1.7f;
  t.kd = 0.1f;
  t.ks = 0.0f;
  t.kv = 0.0f;
  t.ka = 0.0f;
  t.ksBlend = 1.0f;
  t.torqueMax = 50.0f;
  t.velBandwidthHz = 10.0f;
  t.maxSpeed = 45.0f;
  t.accel = 20.0f;
  t.brakeDecel = 40.0f;
  t.posKp = 2.0f;
  t.posTolerance = 0.5f;
  t.tripSpeed = 130.0f;
  return t;
}

Tuning Tuning::sanitized() const {
  const Tuning d = defaults();
  Tuning t = *this;
  t.kp = clampOr(t.kp, 0, 100, d.kp);
  t.ki = clampOr(t.ki, 0, 100, d.ki);
  t.kd = clampOr(t.kd, 0, 10, d.kd);
  t.ks = clampOr(t.ks, 0, config::TORQUE_LIMIT, d.ks);
  t.kv = clampOr(t.kv, 0, 50, d.kv);
  t.ka = clampOr(t.ka, 0, 10, d.ka);
  t.ksBlend = clampOr(t.ksBlend, 0.1f, 20, d.ksBlend);
  t.torqueMax = clampOr(t.torqueMax, 0, config::TORQUE_LIMIT, d.torqueMax);
  t.velBandwidthHz = clampOr(t.velBandwidthHz, 0.5f, config::SENSOR_MAX_BANDWIDTH_HZ, d.velBandwidthHz);
  t.maxSpeed = clampOr(t.maxSpeed, 0.1f, config::SPEED_LIMIT_DPS, d.maxSpeed);
  t.accel = clampOr(t.accel, 0.1f, config::ACCEL_LIMIT_DPS2, d.accel);
  t.brakeDecel = clampOr(t.brakeDecel, 0.1f, config::ACCEL_LIMIT_DPS2, d.brakeDecel);
  t.posKp = clampOr(t.posKp, 0.01f, 50, d.posKp);
  t.posTolerance = clampOr(t.posTolerance, 0.01f, 45, d.posTolerance);
  // Tripping below max speed would make max speed unreachable.
  t.tripSpeed = clampOr(t.tripSpeed, t.maxSpeed * 1.1f, config::SPEED_LIMIT_DPS * 1.5f, d.tripSpeed);
  return t;
}

bool Tuning::operator==(const Tuning& o) const {
  return kp == o.kp && ki == o.ki && kd == o.kd && ks == o.ks && kv == o.kv && ka == o.ka &&
         ksBlend == o.ksBlend &&
         torqueMax == o.torqueMax && velBandwidthHz == o.velBandwidthHz &&
         maxSpeed == o.maxSpeed && accel == o.accel && brakeDecel == o.brakeDecel &&
         posKp == o.posKp && posTolerance == o.posTolerance && tripSpeed == o.tripSpeed;
}

Program Program::defaults() {
  return {config::DEFAULT_SPIN_DELAY_S, config::DEFAULT_SPIN_DURATION_S,
          config::DEFAULT_SPIN_SPEED_DPS, config::DEFAULT_SPIN_CYCLES,
          config::DEFAULT_AUTOSTART};
}

Program Program::sanitized() const {
  Program p = *this;
  p.delaySeconds = std::min(p.delaySeconds, config::MAX_SPIN_DELAY_S);
  p.durationSeconds = std::min(std::max<uint32_t>(p.durationSeconds, 1), config::MAX_SPIN_DURATION_S);
  p.speed = clampOr(p.speed, -config::SPEED_LIMIT_DPS, config::SPEED_LIMIT_DPS,
                    config::DEFAULT_SPIN_SPEED_DPS);
  p.cycles = std::min(p.cycles, config::MAX_SPIN_CYCLES);
  return p;
}

bool Program::operator==(const Program& o) const {
  return delaySeconds == o.delaySeconds && durationSeconds == o.durationSeconds &&
         speed == o.speed && cycles == o.cycles && autostart == o.autostart;
}

Settings Settings::defaults() { return {Tuning::defaults(), Program::defaults(), 0.0}; }
