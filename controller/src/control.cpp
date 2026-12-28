#include "control.h"

#include <math.h>

#include <algorithm>

#include "config.h"
#include "util.h"

using util::clampf;

void SpeedLoop::reset() {
  i_ = p_ = d_ = ff_ = ksFrac_ = 0.0f;
  ksSign_ = 0;
  haveLastV_ = false;
}

int16_t SpeedLoop::update(float vRef, float v, float dt, const Tuning& t, float aRef) {
  const float e = vRef - v;

  const int sign = vRef > 0 ? 1 : (vRef < 0 ? -1 : 0);
  if (sign != ksSign_) {  // standstill or a new direction: fade in again
    ksSign_ = sign;
    ksFrac_ = 0.0f;
  }
  ksFrac_ = std::max(ksFrac_, std::min(1.0f, fabsf(vRef) / t.ksBlend));
  ff_ = t.ks * ksFrac_ * sign + t.kv * vRef + t.ka * aRef;
  p_ = t.kp * e;

  const float dv = (haveLastV_ && dt > 0) ? (v - lastV_) / dt : 0.0f;
  lastV_ = v;
  haveLastV_ = true;
  d_ = -t.kd * dv;

  const float iPrev = i_;
  i_ = clampf(i_ + t.ki * e * dt, -t.torqueMax, t.torqueMax);

  float out = ff_ + p_ + i_ + d_;
  if (out > t.torqueMax) {
    out = t.torqueMax;
    if (e > 0) i_ = std::min(i_, iPrev);  // saturated: don't wind up further
  } else if (out < -t.torqueMax) {
    out = -t.torqueMax;
    if (e < 0) i_ = std::max(i_, iPrev);
  }
  return static_cast<int16_t>(lroundf(out));
}

float slew(float current, float target, float accel, float decel, float dt) {
  const float diff = target - current;
  const bool speedingUp = (current >= 0 && diff > 0) || (current <= 0 && diff < 0);
  const float step = (speedingUp ? accel : decel) * dt;
  if (fabsf(diff) <= step) return target;
  return current + (diff > 0 ? step : -step);
}

float angleProfileSpeed(float err, const Tuning& t) {
  const float dist = fabsf(err);
  float v = t.posKp * dist;
  v = std::min(v, sqrtf(2.0f * t.accel * dist));
  v = std::min(v, t.maxSpeed);
  return err >= 0 ? v : -v;
}
