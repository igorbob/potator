#pragma once

#include <stdint.h>

// Everything that is changed from the web UI and kept across reboots.
// Angles are platform degrees, speeds deg/s, torque in hoverboard command units.

// Gains and limits of the closed loop.
//
//   speed loop:   torque = ks*blend(vref) + kv*vref + ka*aref + kp*e + ki*integral(e) - kd*dv/dt
//                 with e = vref - v, clamped to +-torque_max
//   angle loop:   vref = sign(err) * min(pos_kp*|err|, sqrt(2*accel*|err|), max_speed)
//                 so a move accelerates at accel, cruises at max_speed and brakes at accel.
struct Tuning {
  float kp;              // torque per deg/s of speed error
  float ki;              // torque per deg of accumulated speed error
  float kd;              // torque per deg/s^2 (damping on measured acceleration)
  float ks;              // static friction feedforward, torque units
  float kv;              // speed feedforward, torque per deg/s
  float ka;              // acceleration feedforward, torque per deg/s^2 of planned acceleration
  float ksBlend;         // deg/s: the ks feedforward fades in from standstill up to this speed
  float torqueMax;       // output clamp, torque units
  float velBandwidthHz;  // speed estimator bandwidth: higher = faster but noisier
  float maxSpeed;        // deg/s, cap for speed mode, angle moves and the program
  float accel;           // deg/s^2, for speed changes and angle moves
  float brakeDecel;      // deg/s^2, for the stop button
  float posKp;           // angle loop gain, (deg/s) per deg of error
  float posTolerance;    // deg, angle mode counts as arrived within this
  float tripSpeed;       // deg/s, motors are cut above this (runaway protection)

  static Tuning defaults();
  // Clamped to the allowed ranges; a non-finite value (NaN, inf) becomes its default.
  Tuning sanitized() const;
  bool operator==(const Tuning& o) const;
  bool operator!=(const Tuning& o) const { return !(*this == o); }
};

// The automatic spin program: wait delay -> spin at speed for duration -> repeat.
struct Program {
  uint32_t delaySeconds;
  uint32_t durationSeconds;
  float speed;      // deg/s, signed
  uint16_t cycles;  // 0 = forever
  bool autostart;   // start the program after power-on

  static Program defaults();
  // Clamped to the allowed ranges; a non-finite speed becomes the default.
  Program sanitized() const;
  bool operator==(const Program& o) const;
  bool operator!=(const Program& o) const { return !(*this == o); }
};

// Learned wheel odometry ratios (platform degrees per hall count, 0 = not learned), in the
// order of Odometry's wheels. Kept apart from Settings: they are learned, not set.
struct WheelRatios {
  float ratio[4];
};

struct Settings {
  Tuning tuning;
  Program program;
  double zeroOffset;  // sensor position (deg) that is shown as 0 degrees

  static Settings defaults();
};

// Persistence (settings_nvs.cpp).
namespace settings {

// Load from NVS; falls back to defaults for anything missing or stored by an older layout.
Settings load();

// Save to NVS. Returns false on failure.
bool save(const Settings& s);

// Wheel ratios: all zero when none are stored.
WheelRatios loadWheelRatios();
bool saveWheelRatios(const WheelRatios& r);

}  // namespace settings
