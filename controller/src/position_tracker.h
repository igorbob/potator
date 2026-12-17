#pragma once

#include <stdint.h>

// Turns raw 12-bit angle samples (0..4095 per sensor turn) into a continuous platform position
// and a speed. Pure logic, no I/O: AngleSensor feeds it, the unit tests feed it directly.
//
// - Unwrapping: the raw angle is unwrapped into a multi-turn count, so the platform can turn
//   any number of times.
// - Glitch filter: a sample that jumps more than SENSOR_MAX_STEP_TICKS from the previous one
//   is dropped, up to SENSOR_MAX_GLITCHES_IN_A_ROW times; after that it is accepted (resync).
// - Speed: a critically damped second-order tracking observer on the position. It is smooth
//   and has sub-tick resolution, which a plain difference between samples lacks at low speed.
//   Its bandwidth trades lag for noise.
// - After a gap of more than SENSOR_FAULT_MS without a good sample, the observer restarts at
//   the next sample (speed 0), instead of jumping to make up for the time it ran blind.
class PositionTracker {
 public:
  // degPerTick: platform degrees per raw tick, negative to count the other way round.
  explicit PositionTracker(double degPerTick) : degPerTick_(degPerTick) {}

  void setBandwidth(float hz);

  // One control step of dt seconds. sample is the raw reading of this step, or nullptr when
  // the read failed.
  void update(uint32_t nowMs, float dt, const uint16_t* sample);

  // A good sample arrived within SENSOR_FAULT_MS.
  bool fresh(uint32_t nowMs) const;

  double position() const { return ticks_ * degPerTick_; }  // deg, continuous
  float velocity() const { return velEst_; }                // deg/s
  uint16_t lastRaw() const { return lastRaw_; }
  uint32_t glitches() const { return glitches_; }

 private:
  void restart(uint16_t raw, uint32_t nowMs);

  const double degPerTick_;

  bool started_ = false;
  uint16_t lastRaw_ = 0;
  int64_t ticks_ = 0;  // unwrapped raw count
  uint8_t glitchRun_ = 0;
  uint32_t lastGoodMs_ = 0;
  uint32_t glitches_ = 0;

  // Observer.
  double posEst_ = 0.0;  // deg
  float velEst_ = 0.0f;  // deg/s
  float observerKp_ = 0.0f;
  float observerKi_ = 0.0f;
};
