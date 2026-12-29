// Position of a wheel between hall counts, from the board's edge times (HallTiming).
//
// The simulated wheel has a true position in counts (sector k spans k .. k + 1); the board
// timestamps each edge on its 62.5 us tick and sends a frame every 10 ms.

#include <math.h>
#include <unity.h>

#include "hall_timing.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr double TICK = 1.0 / 16000.0;
constexpr double FRAME = 0.010;
constexpr double SUB = 0.0001;  // simulation step

struct Wheel {
  HallTiming ht;
  double x;           // true position, counts
  double t = 0.0;     // true time, s
  int32_t count;      // what the board counted
  int32_t sent;       // ... as of the last frame
  double edgeTick = -1.0;  // board tick of the last counted edge (-1: none yet)
  double nextFrame = 0.0;

  explicit Wheel(double x0)
      : x(x0), count(static_cast<int32_t>(floor(x0))), sent(count) {}

  // Board time: whole ticks.
  static double tickOf(double t) { return floor(t / TICK); }

  // Move at v counts/s for `seconds`, sending frames as the board does.
  void run(double v, double seconds) {
    const int steps = static_cast<int>(lround(seconds / SUB));
    for (int i = 0; i < steps; i++) {
      t += SUB;
      x += v * SUB;
      const int32_t c = static_cast<int32_t>(floor(x));
      if (c != count) {
        count = c;
        edgeTick = tickOf(t);
      }
      if (t >= nextFrame) {
        nextFrame += FRAME;
        const double tick = tickOf(t);
        sent = count;
        ht.update(count, tick * TICK, edgeTick < 0 ? -1.0 : (tick - edgeTick) * TICK);
      }
    }
  }

  // The estimate now, in counts, from what the frames said.
  double estimate() const { return sent + ht.fraction(t); }
  double error() const { return estimate() - x; }
};

}  // namespace

void test_nothing_known_gives_the_middle() {
  HallTiming h;
  TEST_ASSERT_EQUAL_FLOAT(0.5f, h.fraction(1.0));
  h.update(5, 1.0, -1.0);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, h.fraction(1.1));
  TEST_ASSERT_EQUAL(0, h.direction());
}

void test_follows_a_steady_wheel_between_counts() {
  Wheel w(0.3);
  w.run(8.6, 1.0);  // ~10 deg/s of platform: a count every 116 ms
  TEST_ASSERT_EQUAL(1, w.ht.direction());
  TEST_ASSERT_FLOAT_WITHIN((float)(0.002), (float)(1.0 / 8.6), (float)w.ht.period());
  double worst = 0.0;
  for (int i = 0; i < 200; i++) {
    w.run(8.6, 0.005);
    worst = fmax(worst, fabs(w.error()));
  }
  // Coarse counts are a whole count apart: timed, the error is a tiny part of one.
  TEST_ASSERT_LESS_THAN_FLOAT(0.01f, (float)worst);
}

void test_follows_a_wheel_going_down() {
  Wheel w(10.7);
  w.run(-5.0, 1.0);
  TEST_ASSERT_EQUAL(-1, w.ht.direction());
  double worst = 0.0;
  for (int i = 0; i < 200; i++) {
    w.run(-5.0, 0.005);
    worst = fmax(worst, fabs(w.error()));
  }
  TEST_ASSERT_LESS_THAN_FLOAT(0.01f, (float)worst);
}

void test_fast_wheel_with_several_counts_per_frame() {
  Wheel w(0.0);
  w.run(250.0, 0.5);  // 2.5 counts per frame
  TEST_ASSERT_FLOAT_WITHIN((float)(0.0002), (float)(1.0 / 250.0), (float)w.ht.period());
  double worst = 0.0;
  for (int i = 0; i < 100; i++) {
    w.run(250.0, 0.0037);
    worst = fmax(worst, fabs(w.error()));
  }
  TEST_ASSERT_LESS_THAN_FLOAT(0.03f, (float)worst);
}

void test_a_stopping_wheel_waits_at_the_end_of_its_count() {
  Wheel w(0.2);
  w.run(8.0, 1.0);
  w.run(0.0, 1.0);  // stopped somewhere in the sector
  const double x = w.x;
  // (A sliver past it for the time since the last frame: 10 ms of a count that took 1 s.)
  TEST_ASSERT_TRUE(w.estimate() <= w.sent + 1.02);
  TEST_ASSERT_TRUE(w.estimate() >= x - 1e-9);  // ran ahead at the old pace, up to the end
  // Starting again: no jump back, and the next edge lands where the estimate waits.
  w.run(2.0, 2.0);
  TEST_ASSERT_LESS_THAN_FLOAT(0.05f, (float)fabs(w.error()));
}

void test_slowing_down_stays_continuous_through_the_edges() {
  Wheel w(0.5);
  w.run(10.0, 0.5);
  double prev = w.estimate();
  double biggestStep = 0.0;
  for (int i = 0; i < 400; i++) {
    const double v = 10.0 - 8.0 * i / 400.0;  // 10 -> 2 counts/s over 2 s
    w.run(v, 0.005);
    biggestStep = fmax(biggestStep, fabs(w.estimate() - prev));
    prev = w.estimate();
  }
  // At most what the wheel moves in a step plus a sliver: no jumps at the edges.
  TEST_ASSERT_LESS_THAN_FLOAT(0.06f, (float)biggestStep);
  // Braking hard for the speed (the last count was quicker than this one), the estimate runs
  // ahead at the old pace by a part of a count.
  TEST_ASSERT_LESS_THAN_FLOAT(0.3f, (float)fabs(w.error()));
}

void test_turning_round_forgets_the_pace() {
  Wheel w(0.5);
  w.run(6.0, 1.0);
  w.run(-6.0, 0.4);  // back over at least one edge
  TEST_ASSERT_EQUAL(-1, w.ht.direction());
  // Within one count of the truth, and back to exact once paced again.
  TEST_ASSERT_LESS_THAN_FLOAT(1.0f, (float)fabs(w.error()));
  w.run(-6.0, 0.6);
  TEST_ASSERT_LESS_THAN_FLOAT(0.01f, (float)fabs(w.error()));
}

void test_there_and_back_within_a_frame() {
  // Count 4 -> 5 -> 4 between two frames: the count is unchanged but the edge is new.
  HallTiming h;
  h.update(4, 1.00, 0.050);
  h.update(5, 1.01, 0.002);
  h.update(6, 1.12, 0.001);  // paced now: up
  TEST_ASSERT_EQUAL(1, h.direction());
  h.update(6, 1.13, 0.004);  // edges to 7 and back to 6 since the last frame
  TEST_ASSERT_EQUAL(0, h.direction());
  TEST_ASSERT_EQUAL_FLOAT(0.5f, h.fraction(1.14));
}

void test_unknown_age_changes_nothing() {
  HallTiming h;
  h.update(0, 1.00, 0.0);
  h.update(1, 1.10, 0.0);
  h.update(2, 1.20, 0.0);
  const float f = h.fraction(1.25);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, f);
  h.update(2, 1.21, -1.0);  // the board can't tell (not expected right after an edge)
  TEST_ASSERT_EQUAL_FLOAT(f, h.fraction(1.25));
  TEST_ASSERT_FLOAT_WITHIN((float)(1e-9), (float)(0.1), (float)h.period());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_nothing_known_gives_the_middle);
  RUN_TEST(test_follows_a_steady_wheel_between_counts);
  RUN_TEST(test_follows_a_wheel_going_down);
  RUN_TEST(test_fast_wheel_with_several_counts_per_frame);
  RUN_TEST(test_a_stopping_wheel_waits_at_the_end_of_its_count);
  RUN_TEST(test_slowing_down_stays_continuous_through_the_edges);
  RUN_TEST(test_turning_round_forgets_the_pace);
  RUN_TEST(test_there_and_back_within_a_frame);
  RUN_TEST(test_unknown_age_changes_nothing);
  return UNITY_END();
}
