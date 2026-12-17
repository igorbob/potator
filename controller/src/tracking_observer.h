#pragma once

#include <math.h>

// Critically damped second-order tracking observer: follows a position measurement and
// estimates its rate. Smooth, and with a resolution finer than the measurement's, which a
// plain difference between samples lacks at low speed. The bandwidth trades lag for noise.
// Pure logic; used for the angle sensor (PositionTracker) and the wheel odometry.
class TrackingObserver {
 public:
  void setBandwidth(float hz) {
    const float w = 2.0f * static_cast<float>(M_PI) * hz;
    kp_ = 2.0f * w;
    ki_ = w * w;
  }

  // Start over at position, at rest.
  void reset(double position) {
    pos_ = position;
    vel_ = 0.0f;
  }

  // Predict dt seconds ahead, then correct with the measurement when there is one
  // (measured == nullptr: coast on the current speed).
  void update(float dt, const double* measured) {
    pos_ += vel_ * dt;
    if (measured == nullptr) return;
    const float err = static_cast<float>(*measured - pos_);
    pos_ += kp_ * err * dt;
    vel_ += ki_ * err * dt;
  }

  double position() const { return pos_; }
  float velocity() const { return vel_; }

 private:
  double pos_ = 0.0;
  float vel_ = 0.0f;
  float kp_ = 0.0f;
  float ki_ = 0.0f;
};
