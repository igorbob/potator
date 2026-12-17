#pragma once

#include <math.h>

// Small math helpers shared by the pure-logic modules (no Arduino dependency).
namespace util {

// Clamp v to [lo, hi]. NaN passes through: reject non-finite input before calling this.
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Clamp v to [lo, hi], replacing a non-finite value (NaN, inf) by fallback first.
inline float clampOr(float v, float lo, float hi, float fallback) {
  return clampf(isfinite(v) ? v : fallback, lo, hi);
}

// Wrap an angle in degrees to [0, 360).
inline double wrap360(double a) {
  a = fmod(a, 360.0);
  return a < 0 ? a + 360.0 : a;
}

}  // namespace util
