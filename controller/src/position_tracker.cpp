#include "position_tracker.h"

#include <math.h>
#include <stdlib.h>

#include "config.h"

namespace {

constexpr int32_t TICKS_PER_REV = 4096;

// Change from prev to raw, the shortest way round: [-2048, 2048].
int32_t shortestDelta(uint16_t raw, uint16_t prev) {
  int32_t delta = (int32_t)raw - (int32_t)prev;
  if (delta > TICKS_PER_REV / 2) delta -= TICKS_PER_REV;
  if (delta < -TICKS_PER_REV / 2) delta += TICKS_PER_REV;
  return delta;
}

}  // namespace

void PositionTracker::setBandwidth(float hz) {
  const float w = 2.0f * static_cast<float>(M_PI) * hz;
  observerKp_ = 2.0f * w;
  observerKi_ = w * w;
}

bool PositionTracker::fresh(uint32_t nowMs) const {
  return started_ && nowMs - lastGoodMs_ <= config::SENSOR_FAULT_MS;
}

void PositionTracker::restart(uint16_t raw, uint32_t nowMs) {
  if (!started_) {
    ticks_ = raw;  // first reading ever: start the multi-turn count at the absolute angle
  } else {
    // After a gap: continue the count the shortest way round. The platform may have moved
    // too far for the glitch filter, so this sample is accepted unconditionally.
    ticks_ += shortestDelta(raw, lastRaw_);
  }
  started_ = true;
  lastRaw_ = raw;
  lastGoodMs_ = nowMs;
  glitchRun_ = 0;
  posEst_ = position();
  velEst_ = 0.0f;
}

void PositionTracker::update(uint32_t nowMs, float dt, const uint16_t* sample) {
  bool good = sample != nullptr;

  if (good && !fresh(nowMs)) {
    restart(*sample, nowMs);
    return;
  }

  if (good) {
    const int32_t delta = shortestDelta(*sample, lastRaw_);

    if (abs(delta) > config::SENSOR_MAX_STEP_TICKS &&
        glitchRun_ < config::SENSOR_MAX_GLITCHES_IN_A_ROW) {
      glitchRun_++;
      glitches_++;
      good = false;
    } else {
      glitchRun_ = 0;
      lastRaw_ = *sample;
      ticks_ += delta;
      lastGoodMs_ = nowMs;
    }
  }

  if (!started_) return;

  // Predict, then correct with the measurement when there is one.
  posEst_ += velEst_ * dt;
  if (good) {
    const float err = (float)(position() - posEst_);
    posEst_ += observerKp_ * err * dt;
    velEst_ += observerKi_ * err * dt;
  }
}
