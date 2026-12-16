#pragma once

#include <stdint.h>

#include "settings.h"

// Building blocks of the closed loop. Pure math: no I/O, no time source.

// Speed loop: PID on the speed error plus feedforward, output in hoverboard torque units.
//
//   torque = ks*blend(vref) + kv*vref + kp*e + I - kd*dv/dt,   e = vref - v
//
// The integral I is kept in torque units, so changing ki while running does not make the
// output jump. It is clamped to +-torque_max and stops integrating while the output is
// saturated in the direction of the error (anti-windup).
class SpeedLoop {
 public:
  void reset();
  int16_t update(float vRef, float v, float dt, const Tuning& t);

  // Last contributions, for the web UI.
  float pTerm() const { return p_; }
  float iTerm() const { return i_; }
  float dTerm() const { return d_; }
  float ffTerm() const { return ff_; }

 private:
  float i_ = 0.0f;
  float p_ = 0.0f;
  float d_ = 0.0f;
  float ff_ = 0.0f;
  float lastV_ = 0.0f;
  bool haveLastV_ = false;
};

// Move a speed setpoint towards target by at most rate*dt. Speeding up (away from zero) is
// limited by accel, slowing down by decel.
float slew(float current, float target, float accel, float decel, float dt);

// Speed that brings the platform to an angle error err (deg) without overshoot: proportional
// close to the target, limited by what can still be braked at accel, and by max_speed.
float angleProfileSpeed(float err, const Tuning& t);
