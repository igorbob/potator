#pragma once

#include <stdint.h>

#include "settings.h"

// Building blocks of the closed loop. Pure math: no I/O, no time source.

// Speed loop: PID on the speed error plus feedforward, output in hoverboard torque units.
//
//   torque = ks*blend(vref) + kv*vref + ka*aref + kp*e + I - kd*dv/dt,   e = vref - v
//
// blend fades ks in linearly from standstill up to ks_blend deg/s, so the platform is not
// kicked loose. It only ever rises during a move (it starts over when vref returns to zero or
// changes sign): at the end of a move, where vref falls back towards zero, full ks stays on,
// so the platform does not stall short of the target. aref is the planned acceleration (the slope of the ramped setpoint): ka
// supplies the torque the inertia needs, positive while speeding up and negative while
// braking, so the PID does not have to wait for a speed error first.
//
// The integral I is kept in torque units, so changing ki while running does not make the
// output jump. It is clamped to +-torque_max and stops integrating while the output is
// saturated in the direction of the error (anti-windup).
class SpeedLoop {
 public:
  void reset();
  int16_t update(float vRef, float v, float dt, const Tuning& t, float aRef = 0.0f);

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
  float ksFrac_ = 0.0f;  // share of ks applied, see blend above
  int ksSign_ = 0;       // sign of vref that ksFrac_ belongs to
  float lastV_ = 0.0f;
  bool haveLastV_ = false;
};

// Move a speed setpoint towards target by at most rate*dt. Speeding up (away from zero) is
// limited by accel, slowing down by decel.
float slew(float current, float target, float accel, float decel, float dt);

// Speed that brings the platform to an angle error err (deg) without overshoot: proportional
// close to the target, limited by what can still be braked at accel, and by max_speed.
float angleProfileSpeed(float err, const Tuning& t);
