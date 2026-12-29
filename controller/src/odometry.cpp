#include "odometry.h"

#include <math.h>

#include <algorithm>

#include "config.h"
#include "hoverboard_protocol.h"

static_assert(config::ODO_SLIP_STORM_COUNT >= 1 && config::ODO_SLIP_STORM_COUNT <= 8,
              "slipTimes_ holds up to 8 slips");

namespace {

// Share of the recent-travel memory that this step's travel makes up: old disagreements fade
// out with travel, not with time, so a platform at rest keeps them.
double travelFraction(double travel) {
  return std::min(1.0, fabs(travel) / static_cast<double>(config::ODO_TRAVEL_WINDOW_DEG));
}

// Median of v[0..n), n >= 1. Reorders v.
double medianOf(double* v, size_t n) {
  std::sort(v, v + n);
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

// How far the wheels moved from prev to now: the mean change of those that agree with the
// median (a wheel running off on its own doesn't count). The mean is finer than the median:
// the wheels' counts step at different moments.
// With no majority (two wheels, or two against two, apart by more than twice
// ODO_AGREE_DEG): the change closest to the expected one. A wheel that jumps is then left
// out, and wheels that drift apart don't stall the position.
double robustChange(const double* now, const double* prev, size_t n, double expected) {
  double sorted[Odometry::NUM_WHEELS];
  std::copy(now, now + n, sorted);
  const double med = medianOf(sorted, n);
  double sum = 0.0;
  size_t used = 0;
  for (size_t i = 0; i < n; i++) {
    if (fabs(now[i] - med) <= config::ODO_AGREE_DEG) {
      sum += now[i] - prev[i];
      used++;
    }
  }
  if (used > 0) return sum / used;
  double best = now[0] - prev[0];
  for (size_t i = 1; i < n; i++) {
    const double d = now[i] - prev[i];
    if (fabs(d - expected) < fabs(best - expected)) best = d;
  }
  return best;
}

bool plausibleRatio(double r) {
  const double nominal = Odometry::nominalRatio();
  return fabs(r) >= nominal / config::ODO_RATIO_TOLERANCE &&
         fabs(r) <= nominal * config::ODO_RATIO_TOLERANCE;
}

}  // namespace

float Odometry::nominalRatio() {
  // One wheel turn is HALL_EDGES_PER_WHEEL_REV counts and rolls pi*D along a circle of
  // 2*pi*R, which turns the platform by 360 * D / (2R) degrees.
  return 360.0f * config::WHEEL_DIAMETER_M / (2.0f * config::WHEEL_TRACK_RADIUS_M) /
         hoverboard_protocol::HALL_EDGES_PER_WHEEL_REV;
}

void Odometry::setBandwidth(float hz) {
  bandwidthHz_ = hz;
  observerHz_ = -1.0f;  // set in the next step
}

void Odometry::setRatios(const float ratios[NUM_WHEELS]) {
  // Stored ratios count as learned over ODO_CALIBRATED_DEG only, so they follow quickly if
  // the tyres have changed since.
  const double windows = config::ODO_CALIBRATED_DEG / config::ODO_LEARN_WINDOW_DEG;
  for (size_t i = 0; i < NUM_WHEELS; i++) {
    Wheel& w = wheels_[i];
    forget(w);
    const double r = ratios[i];
    if (!isfinite(r) || !plausibleRatio(r)) continue;
    const double counts = config::ODO_LEARN_WINDOW_DEG / fabs(r);  // per window
    w.sxx = windows * counts * counts;
    w.sxy = r * w.sxx;
    w.ratio = static_cast<float>(r);
    w.learnedDeg = config::ODO_CALIBRATED_DEG;
    w.calibrated = true;
  }
}

void Odometry::resetCalibration() {
  for (Wheel& w : wheels_) forget(w);
}

void Odometry::forget(Wheel& w) {
  w.ratio = 0.0f;
  w.calibrated = false;
  w.sxy = w.sxx = 0.0;
  w.learnedDeg = 0.0f;
  w.rejects = 0;
  w.winOk = false;
  w.resid = 0.0;
}

double Odometry::takeOffsetCorrection() {
  const double c = offsetCorrection_;
  offsetCorrection_ = 0.0;
  return c;
}

double Odometry::takeFrameShift() {
  const double s = frameShift_;
  frameShift_ = 0.0;
  return s;
}

bool Odometry::setRelativePosition(double pos) {
  if (havePosition_) return false;
  if (source_ == Source::Wheels) h_ += pos - position_;
  position_ = pos;
  return true;
}

Odometry::WheelInfo Odometry::wheel(size_t i) const {
  const Wheel& w = wheels_[i];
  return {w.active, w.calibrated, w.active && !w.calibrated, w.ratio, w.learnedDeg, w.deviation,
          w.slips};
}

double Odometry::usedRatio(size_t i) const {
  const Wheel& w = wheels_[i];
  return w.calibrated ? w.ratio : config::WHEEL_COUNT_SIGN[i] * nominalRatio();
}

// ---------------------------------------------------------------- step

void Odometry::update(const Input& in) {
  countWheels(in);

  const bool sensorStep = in.sensorOk && prevSensorOk_;
  const double dS = sensorStep ? in.sensorPos - prevSensorPos_ : 0.0;

  learn(in, sensorStep && source_ == Source::Sensor && !blocked_, dS);
  // In sensor mode the sensor decides which wheel slipped; otherwise the wheels vote.
  const bool sensorJudges = source_ == Source::Sensor && sensorStep;
  updateConsensus(in.dt, !sensorJudges);

  if (sensorJudges) {
    compareWithSensor(in, dS);
  } else {
    blocked_ = false;
    recentWheels_ = recentSensor_ = 0.0;
  }

  selectSource(in, dS, sensorStep);

  switch (source_) {
    case Source::Sensor:
      position_ = in.sensorPos;
      velocity_ = in.sensorVel;
      havePosition_ = true;
      break;
    case Source::Wheels:
      position_ = pw_ + h_;
      velocity_ = observer_.velocity();
      break;
    case Source::None:
      velocity_ = 0.0f;
      break;
  }

  prevSensorOk_ = in.sensorOk;
  if (in.sensorOk) prevSensorPos_ = in.sensorPos;
}

void Odometry::countWheels(const Input& in) {
  // Wheels without a learned ratio run at the nominal one when there is nothing better: no
  // trusted sensor, too few learned wheels.
  size_t learned = 0;
  for (size_t i = 0; i < NUM_WHEELS; i++) learned += in.wheels[i].valid && wheels_[i].calibrated;
  nominal_ = (!in.sensorOk || source_ == Source::Wheels) && learned < config::ODO_MIN_WHEELS;

  activeCount_ = 0;
  size_t timedCount = 0;
  for (size_t i = 0; i < NUM_WHEELS; i++) {
    Wheel& w = wheels_[i];
    const WheelInput& wi = in.wheels[i];
    w.wasActive = w.active;
    if (!wi.valid) {
      w.havePrev = false;
      w.active = false;
      w.winOk = false;
      w.deviation = 0.0f;
      continue;
    }
    w.fresh = !w.havePrev;
    if (w.fresh) {
      w.havePrev = true;
      w.prevCount = wi.count;
      w.pos = 0.0;
    }
    const int32_t dc = wi.count - w.prevCount;
    w.prevCount = wi.count;
    w.pos += usedRatio(i) * dc;
    // Timed: where the edge times put the wheel now. Otherwise the count is ageS old: move it
    // on to the present at the wheels' own speed. (The offset between the two ways is taken
    // up by the wheel's anchor, like any other.)
    const double between = wi.timed ? usedRatio(i) * wi.frac
                                     : (consensusValid_ ? observer_.velocity() : 0.0f) * wi.ageS;
    const double now = w.pos + between;
    w.dNow = w.fresh ? 0.0 : now - w.now;
    w.now = now;
    w.active = w.calibrated || nominal_;
    activeCount_ += w.active;
    timedCount += w.active && wi.timed;
    if (w.active && !w.calibrated && source_ == Source::Wheels) usedNominal_ = true;
  }

  timed_ = activeCount_ > 0 && timedCount == activeCount_;
  const float hz = std::min(bandwidthHz_, timed_ ? config::ODO_MAX_BANDWIDTH_TIMED_HZ
                                                 : config::ODO_MAX_BANDWIDTH_HZ);
  if (hz != observerHz_) {
    observerHz_ = hz;
    observer_.setBandwidth(hz);
  }
}

// ---------------------------------------------------------------- learning

void Odometry::startWindow() {
  winActive_ = true;
  winTravel_ = 0.0;
  eventInWindow_ = false;
  for (Wheel& w : wheels_) {
    w.winOk = w.havePrev;
    w.winStart = w.prevCount;
  }
}

void Odometry::learn(const Input& in, bool ok, double dS) {
  if (!ok) {
    winActive_ = false;
    return;
  }
  if (!winActive_) {
    startWindow();
    return;
  }

  winTravel_ += dS;
  for (size_t i = 0; i < NUM_WHEELS; i++) {
    if (!in.wheels[i].valid || wheels_[i].fresh) wheels_[i].winOk = false;
  }
  if (fabs(winTravel_) < config::ODO_LEARN_WINDOW_DEG) return;

  if (!eventInWindow_) {
    for (Wheel& w : wheels_) {
      if (w.winOk) learnWheel(w, winTravel_, w.prevCount - w.winStart);
    }
  }
  startWindow();
}

void Odometry::learnWheel(Wheel& w, double dS, int32_t dc) {
  if (w.calibrated && fabs(dS - w.ratio * dc) > config::ODO_SLIP_DEG) {
    // Disagrees with what was learned: a slip, or the ratio is wrong. Many in a row: relearn.
    if (++w.rejects >= config::ODO_RELEARN_WINDOWS) forget(w);
    return;
  }
  w.rejects = 0;
  if (dc == 0) return;  // not counting at all (lifted, or no halls): nothing to learn

  const double fade = exp(-fabs(dS) / config::ODO_LEARN_MEMORY_DEG);
  w.sxy = fade * w.sxy + dS * dc;
  w.sxx = fade * w.sxx + static_cast<double>(dc) * dc;
  w.learnedDeg = std::min(w.learnedDeg + static_cast<float>(fabs(dS)), 1e6f);

  const double r = w.sxy / w.sxx;
  if (plausibleRatio(r)) {
    w.ratio = static_cast<float>(r);
    if (w.learnedDeg >= config::ODO_CALIBRATED_DEG) w.calibrated = true;
  } else {
    w.ratio = 0.0f;
    w.calibrated = false;
  }
}

// ---------------------------------------------------------------- comparing

void Odometry::updateConsensus(float dt, bool checkOutliers) {
  double aNow[NUM_WHEELS], aPrev[NUM_WHEELS];
  size_t n = 0;     // active wheels
  size_t cont = 0;  // of which active in the previous step as well
  for (Wheel& w : wheels_) {
    if (!w.active) continue;
    n++;
    if (!joining(w)) {
      aNow[cont] = w.now - w.anchor;
      aPrev[cont] = w.aPrev;
      cont++;
    }
  }
  dPw_ = 0.0;
  if (n == 0) {
    consensusValid_ = false;
    return;
  }

  if (!consensusValid_ || cont == 0) {
    // (Re)start: all wheels agree on the current position.
    pw_ = position_;
    for (Wheel& w : wheels_) w.anchor = w.now - pw_;
    observer_.reset(pw_);
    consensusValid_ = true;
  } else {
    // Move with the wheels that were there before; newcomers then join in at the current
    // consensus.
    dPw_ = robustChange(aNow, aPrev, cont, observer_.velocity() * dt);
    pw_ += dPw_;
    for (Wheel& w : wheels_) {
      if (joining(w)) w.anchor = w.now - pw_;
    }
  }

  // Let old disagreements between the wheels fade with travel, and catch a wheel that runs
  // off on its own. Two wheels alone can't tell which one slipped: both are pulled together.
  const double fade = travelFraction(dPw_);
  for (Wheel& w : wheels_) {
    if (!w.active) continue;
    const double q = w.now - w.anchor - pw_;
    if (checkOutliers && fabs(q) > config::ODO_SLIP_DEG) {
      if (n >= 3) w.slips++;
      w.anchor = w.now - pw_;
    } else {
      w.anchor += q * fade;
    }
    w.aPrev = w.now - w.anchor;
    if (checkOutliers) w.deviation = static_cast<float>(q);
  }

  observer_.update(dt, &pw_);
}

void Odometry::wheelSlipped(Wheel& w) {
  w.slips++;
  w.resid = 0.0;
  w.winOk = false;  // keep the slip out of the ratio
  // A wheel that disagrees all the time has the wrong ratio rather than bad luck.
  if (++w.rejects >= config::ODO_RELEARN_WINDOWS) forget(w);
  if (consensusValid_) {
    w.anchor = w.now - pw_;
    w.aPrev = pw_;
  }
}

void Odometry::correct(double e) { offsetCorrection_ += e; }

void Odometry::compareWithSensor(const Input& in, double dS) {
  size_t n = 0;
  for (const Wheel& w : wheels_) n += w.active;

  // Did the sensor move along with the wheels over the last few degrees of wheel travel? If it
  // hardly did, the platform is stuck and the wheels spin, or the belt slips completely:
  // blocked. Counted in travel, not time, so it works at any speed. A sudden jump of the
  // sensor (a belt slip) is clipped to the wheels' step, so it doesn't count as standing still.
  const double fadeW = std::min(1.0, fabs(dPw_) / config::ODO_BLOCKED_WINDOW_DEG);
  const double along = std::max(-fabs(dPw_) - 0.5, std::min(dS, fabs(dPw_) + 0.5));
  recentWheels_ += dPw_ - recentWheels_ * fadeW;
  recentSensor_ += along - recentSensor_ * fadeW;
  const bool enoughWheels = consensusValid_ && n >= config::ODO_MIN_WHEELS;
  const bool stuckByTravel = enoughWheels && fabs(recentWheels_) >= config::ODO_AGREE_DEG &&
                             fabs(recentSensor_) <= config::ODO_STUCK_SHARE * fabs(recentWheels_);
  blocked_ = stuckByTravel && fabs(recentWheels_) >= config::ODO_BLOCKED_DEG;
  if (blocked_) {
    blockedEvents_++;
    recentWheels_ = recentSensor_ = 0.0;
  }
  // The same, quicker but rougher, from the two speed estimates: lets the slip decisions
  // below wait while it isn't clear yet whether the platform is stuck.
  const float wheelSpeed = fabsf(observer_.velocity());
  const bool stuckBySpeed = enoughWheels && wheelSpeed > config::ODO_STUCK_MIN_DPS &&
                            fabsf(in.sensorVel) < config::ODO_STUCK_SHARE * wheelSpeed;

  // Each wheel's disagreement with the sensor over recent travel (the wheels' travel: a jump
  // of the sensor is no travel). Forgotten when blocked: the wheels' travel then was not the
  // platform's, and not the belt's fault.
  const double fade = travelFraction(dPw_);
  double r[NUM_WHEELS];
  n = 0;
  for (Wheel& w : wheels_) {
    if (!w.active) continue;
    if (joining(w) || blocked_) {
      w.resid = 0.0;
    } else {
      w.resid += w.dNow - dS;
      w.resid -= w.resid * fade;
    }
    w.deviation = static_cast<float>(w.resid);
    r[n++] = w.resid;
  }
  if (stuckByTravel || stuckBySpeed || n == 0) return;  // decide later

  // The sensor against the wheels: if most wheels agree with each other and not with the
  // sensor, the sensor (belt) slipped. Right after a slip the belt may still be creeping, so
  // for a while a smaller disagreement is corrected too, as part of the same slip.
  const bool tail = tailTravel_ > 0.0;
  tailTravel_ = std::max(0.0, tailTravel_ - fabs(dS));
  double sorted[NUM_WHEELS];
  std::copy(r, r + n, sorted);
  const double m = medianOf(sorted, n);
  size_t agree = 0;
  double agreeSum = 0.0;
  for (size_t i = 0; i < n; i++) {
    if (fabs(r[i] - m) <= config::ODO_AGREE_DEG) {
      agree++;
      agreeSum += r[i];
    }
  }
  const bool newSlip = fabs(m) > config::ODO_SLIP_DEG;
  const bool creep = tail && fabs(m) > config::ODO_CREEP_DEG;
  if ((newSlip || creep) && agree >= 2 && 2 * agree > n) {
    // resid = wheels - sensor, so the sensor is off by -mean: correct the zero offset by that.
    const double e = -agreeSum / agree;
    correct(e);
    if (newSlip) {
      lastCorrection_ = e;
      creepSum_ = 0.0;
      registerSlip(in.nowMs);
    } else {
      // Still creeping after a slip: part of the same slip, until it adds up to another one.
      lastCorrection_ += e;
      creepSum_ += fabs(e);
      if (creepSum_ >= config::ODO_SLIP_DEG) {
        creepSum_ = 0.0;
        registerSlip(in.nowMs);
      }
    }
    tailTravel_ = config::ODO_TRAVEL_WINDOW_DEG;
    eventInWindow_ = true;
    for (Wheel& w : wheels_) w.resid += e;
    return;
  }

  // A wheel slipped when it disagrees with the others, the sensor counting as one of them
  // (residual 0). Residuals that rise together are the sensor drifting, not the wheels.
  for (size_t i = 0, k = 0; i < NUM_WHEELS; i++) {
    Wheel& w = wheels_[i];
    if (!w.active) continue;
    double others[NUM_WHEELS];
    size_t m2 = 0;
    others[m2++] = 0.0;  // the sensor
    for (size_t j = 0; j < n; j++) {
      if (j != k) others[m2++] = r[j];
    }
    k++;
    if (fabs(w.resid - medianOf(others, m2)) > config::ODO_SLIP_DEG) wheelSlipped(w);
  }
}

void Odometry::registerSlip(uint32_t now) {
  sensorSlips_++;
  slipTimes_[slipIdx_] = now;
  slipIdx_ = (slipIdx_ + 1) % config::ODO_SLIP_STORM_COUNT;
  if (slipCount_ < config::ODO_SLIP_STORM_COUNT) slipCount_++;
}

bool Odometry::slipStorm(uint32_t now) const {
  if (slipCount_ < config::ODO_SLIP_STORM_COUNT) return false;
  // slipIdx_ points at the oldest of the last ODO_SLIP_STORM_COUNT slips.
  return now - slipTimes_[slipIdx_] <= config::ODO_SLIP_STORM_MS;
}

// ---------------------------------------------------------------- source

void Odometry::enterWheels(const Input& in, WheelsReason reason) {
  source_ = Source::Wheels;
  reason_ = reason;
  // Carry on from the sensor: its current reading if there is one (it matches the zero offset
  // including any correction made in this step), else the last position (pw_ has already
  // moved on by this step's dPw_).
  h_ = in.sensorOk ? in.sensorPos - pw_ : position_ - (pw_ - dPw_);
  wheelsEnteredPw_ = pw_;
  usedNominal_ = false;
  trusting_ = false;
  blocked_ = false;
  if (reason == WheelsReason::SensorSlipping) headingUncertain_ = true;
}

// Back from the wheels to the sensor. The difference goes into the zero offset, so the
// position goes on smoothly. Whole turns only after wheels at the nominal ratio: they were not
// that exact, while the sensor's angle within a turn still is (unless the belt slipped
// meanwhile, which can't be told then).
void Odometry::returnToSensor(const Input& in) {
  const double e = in.sensorPos - (pw_ + h_);
  const double turns = 360.0 * round(e / 360.0);
  returnGap_ = e - turns;
  enterSensor(usedNominal_ ? turns : e);
}

// correction: what goes into the zero offset, including whole turns the sensor may have lost
// count of while it was away.
void Odometry::enterSensor(double correction) {
  if (correction != 0.0) {
    correct(correction);
    // The wheels' error over a long way is in it now.
    if (!usedNominal_ && fabs(pw_ - wheelsEnteredPw_) > config::ODO_TRAVEL_WINDOW_DEG) {
      headingUncertain_ = true;
    }
  }
  source_ = Source::Sensor;
  reason_ = WheelsReason::None;
  slipCount_ = 0;
  tailTravel_ = 0.0;
  creepSum_ = 0.0;
  recentWheels_ = recentSensor_ = 0.0;
  blocked_ = false;
  for (Wheel& w : wheels_) w.resid = 0.0;
}

void Odometry::selectSource(const Input& in, double dS, bool sensorStep) {
  const bool wheelsUsable = consensusValid_ && activeCount_ >= config::ODO_MIN_WHEELS;

  switch (source_) {
    case Source::None:
      if (in.sensorOk) {
        enterSensor(0.0);
      } else if (wheelsUsable) {
        // It may have moved while there was no position at all.
        if (havePosition_) headingUncertain_ = true;
        enterWheels(in, havePosition_ ? WheelsReason::SensorLost : WheelsReason::NoSensor);
      }
      break;

    case Source::Sensor:
      if (!in.sensorOk) {
        if (wheelsUsable && havePosition_) enterWheels(in, WheelsReason::SensorLost);
        else source_ = Source::None;
      } else if (slipStorm(in.nowMs)) {
        slipCount_ = 0;
        if (wheelsUsable) enterWheels(in, WheelsReason::SensorSlipping);
        else headingUncertain_ = true;  // nothing better to go on: keep correcting
      }
      break;

    case Source::Wheels: {
      if (in.sensorOk && !havePosition_) {
        // The first sensor position since power-on: from here positions are absolute. The
        // zero offset (the sensor's) stays; what was relative follows the jump.
        frameShift_ += in.sensorPos - position_;
        headingUncertain_ = false;
        enterSensor(0.0);
        break;
      }
      if (!wheelsUsable) {
        if (in.sensorOk) returnToSensor(in);
        else source_ = Source::None;
        break;
      }
      if (!in.sensorOk) {
        trusting_ = false;
        break;
      }
      if (!sensorStep) {
        // The sensor is back. If it was only lost (not slipping) and still agrees with the
        // wheels, apart from whole turns it may have missed, take it straight back. Wheels at
        // the nominal ratio know less than the sensor: take it back anyway.
        const double e = in.sensorPos - (pw_ + h_);
        const double offTurns = e - 360.0 * round(e / 360.0);
        if (reason_ == WheelsReason::SensorLost &&
            (usedNominal_ || fabs(offTurns) <= config::ODO_SLIP_DEG)) {
          returnToSensor(in);
          break;
        }
      }
      // Otherwise it has to agree with the wheels for a while first.
      if (!trusting_ || !sensorStep) {
        trusting_ = true;
        trustSinceMs_ = in.nowMs;
        trustResid_ = 0.0;
        trustTravel_ = 0.0;
        break;
      }
      trustResid_ += dS - dPw_;
      trustResid_ -= trustResid_ * travelFraction(dPw_);
      if (fabs(trustResid_) > config::ODO_SLIP_DEG) {
        trustSinceMs_ = in.nowMs;  // disagreed: start over
        trustResid_ = 0.0;
        trustTravel_ = 0.0;
        break;
      }
      trustTravel_ += fabs(dS);
      if (in.nowMs - trustSinceMs_ >= config::ODO_SENSOR_TRUST_MS &&
          trustTravel_ >= config::ODO_SENSOR_TRUST_DEG) {
        returnToSensor(in);
      }
      break;
    }
  }
}

// ---------------------------------------------------------------- names

const char* Odometry::sourceName(Source s) {
  switch (s) {
    case Source::None: return "none";
    case Source::Sensor: return "sensor";
    case Source::Wheels: return "wheels";
  }
  return "?";
}

const char* Odometry::reasonName(WheelsReason r) {
  switch (r) {
    case WheelsReason::None: return "";
    case WheelsReason::SensorLost: return "angle sensor lost";
    case WheelsReason::SensorSlipping: return "magnet belt slipping";
    case WheelsReason::NoSensor: return "no angle sensor";
  }
  return "?";
}
