#pragma once

#include <stdint.h>

// Where one wheel is between two hall counts, from the times of its hall edges. Pure logic.
//
// A hall count is ~1.2 deg of platform: too coarse to measure a slow speed from the counts
// alone. The boards also report how long ago each wheel's last counted edge was, on their own
// 62.5 us clock (hoverboard_protocol.h), which gives the time of every edge, and with it the
// time the wheel took for the last count. The wheel is assumed to go on at that pace:
//
//   sector `count` spans count .. count + 1 (count + 1 is where the next count up happens)
//   last edge up:    the wheel entered at count,     position count + f
//   last edge down:  the wheel entered at count + 1, position count + 1 - f
//   f = time since the edge / time the last count took, but at most 1 at the time of the
//       last frame: the wheel hadn't left the sector then (no edge), so a slowing wheel waits
//       at the far end. After the frame it may have (the next frame tells): f goes on at the
//       pace, or slower if the count has taken longer than the last one already.
//
// Position is then continuous through every edge of a wheel that keeps its pace or slows
// down; one that speeds up jumps ahead by what it gained. Unknown cases (no edge yet, the
// direction just turned) give the middle of the sector or the boundary just crossed.
//
// Times are board seconds, continuous (the receiver unwraps the board's tick).
class HallTiming {
 public:
  void reset() { *this = HallTiming(); }

  // One feedback frame: the wheel's count (continuous), the board time the frame was filled
  // in, and how long before that the last counted edge was (negative: not known).
  void update(int32_t count, double sampleT, double edgeAge);

  // Position within the current sector at board time t: 0 .. 1, a little past it for the
  // time since the last frame. See above.
  float fraction(double t) const;

  // Board seconds the last count took (0 = not known: no two edges the same way yet).
  double period() const { return period_; }
  // Direction of the last edge: +1, -1, or 0 when not known.
  int direction() const { return dir_; }

 private:
  bool have_ = false;
  int32_t count_ = 0;
  bool haveEdge_ = false;  // edgeT_ is the time of the last counted edge
  double edgeT_ = 0.0;
  double sampleT_ = 0.0;   // board time of the last frame
  int8_t dir_ = 0;
  double period_ = 0.0;
};
