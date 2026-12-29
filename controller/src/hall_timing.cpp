#include "hall_timing.h"

namespace {
// Edge times from two frames are the same edge when they differ by less than this. On the
// board's clock they are exactly equal; two different edges of one wheel are milliseconds
// apart even at full speed (~9 ms at 130 deg/s).
constexpr double SAME_EDGE_S = 0.5e-3;
}  // namespace

void HallTiming::update(int32_t count, double sampleT, double edgeAge) {
  const bool ageKnown = edgeAge >= 0.0;
  const double edgeT = sampleT - edgeAge;
  sampleT_ = sampleT;

  if (!have_) {
    // The first frame: where the wheel is, not which way it went.
    have_ = true;
    count_ = count;
    haveEdge_ = ageKnown;
    edgeT_ = edgeT;
    dir_ = 0;
    period_ = 0.0;
    return;
  }

  const int32_t dc = count - count_;
  count_ = count;
  const bool newEdge = ageKnown && (!haveEdge_ || edgeT > edgeT_ + SAME_EDGE_S);

  if (dc == 0) {
    if (newEdge) {
      // Edges that cancelled out (there and back within a frame): the wheel turned round.
      edgeT_ = edgeT;
      haveEdge_ = true;
      dir_ = 0;
      period_ = 0.0;
    }
    return;
  }

  const int8_t dir = dc > 0 ? 1 : -1;
  if (!newEdge) {
    // Counted, but no edge time to go with it (not expected): position only.
    haveEdge_ = false;
    dir_ = dir;
    period_ = 0.0;
    return;
  }
  // The same way as the edge before: the wheel took (edgeT - edgeT_) for |dc| counts.
  const bool paced = haveEdge_ && dir_ == dir;
  period_ = paced ? (edgeT - edgeT_) / (dc > 0 ? dc : -dc) : 0.0;
  edgeT_ = edgeT;
  haveEdge_ = true;
  dir_ = dir;
}

float HallTiming::fraction(double t) const {
  if (!have_ || dir_ == 0 || !haveEdge_) return 0.5f;
  double f = 0.0;
  if (period_ > 0.0) {
    // Up to the frame: at the last pace, but not past the end of the sector (no edge yet).
    const double age = sampleT_ > edgeT_ ? sampleT_ - edgeT_ : 0.0;
    f = age < period_ ? age / period_ : 1.0;
    // Since the frame the wheel may have crossed into the next sector, which the next frame
    // tells: go on at the pace, or slower if this count has taken longer already.
    const double since = t > sampleT_ ? t - sampleT_ : 0.0;
    f += since / (age > period_ ? age : period_);
  }
  return static_cast<float>(dir_ > 0 ? f : 1.0 - f);
}
