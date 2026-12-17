// Multi-turn unwrapping, glitch filter and speed observer of the angle sensor.

#include <unity.h>

#include "config.h"
#include "position_tracker.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr double DEG_PER_TICK = 360.0 / 4096;
constexpr float DT = 0.005f;

// Feeds samples at the control rate.
struct Feeder {
  PositionTracker tracker{DEG_PER_TICK};
  uint32_t now = 1000;
  Feeder() { tracker.setBandwidth(10.0f); }
  void sample(uint16_t raw) {
    now += 5;
    tracker.update(now, DT, &raw);
  }
  void missing() {
    now += 5;
    tracker.update(now, DT, nullptr);
  }
};

}  // namespace

void test_first_sample_gives_absolute_angle() {
  Feeder f;
  TEST_ASSERT_FALSE(f.tracker.fresh(f.now));
  f.sample(1024);
  TEST_ASSERT_TRUE(f.tracker.fresh(f.now));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 90.0, f.tracker.position());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, f.tracker.velocity());
}

void test_unwraps_across_zero_both_ways() {
  Feeder f;
  f.sample(4090);
  f.sample(5);  // forward through zero: +11 ticks
  TEST_ASSERT_FLOAT_WITHIN(1e-6, (4096 + 5) * DEG_PER_TICK, f.tracker.position());
  f.sample(4000);  // back through zero: -101 ticks
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 4000 * DEG_PER_TICK, f.tracker.position());
}

void test_counts_many_turns() {
  Feeder f;
  uint32_t raw = 0;
  f.sample(0);
  for (int i = 0; i < 4096 * 3 / 100; i++) {  // 3 turns in steps of 100 ticks
    raw += 100;
    f.sample(raw % 4096);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6, raw * DEG_PER_TICK, f.tracker.position());
}

void test_inverted_direction() {
  PositionTracker t(-DEG_PER_TICK);
  uint16_t a = 100, b = 200;
  t.update(5, DT, &a);
  t.update(10, DT, &b);
  TEST_ASSERT_TRUE(t.position() < 0);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -200 * DEG_PER_TICK, t.position());
}

void test_single_glitch_is_dropped() {
  Feeder f;
  f.sample(1000);
  f.sample(3000);  // impossible jump
  TEST_ASSERT_EQUAL_UINT32(1, f.tracker.glitches());
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1000 * DEG_PER_TICK, f.tracker.position());
  f.sample(1001);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1001 * DEG_PER_TICK, f.tracker.position());
}

void test_persistent_jump_is_accepted_after_resync() {
  Feeder f;
  f.sample(1000);
  for (int i = 0; i < config::SENSOR_MAX_GLITCHES_IN_A_ROW; i++) f.sample(2000);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1000 * DEG_PER_TICK, f.tracker.position());
  f.sample(2000);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 2000 * DEG_PER_TICK, f.tracker.position());
}

void test_observer_converges_to_constant_speed() {
  Feeder f;
  // 36 deg/s = 0.18 deg per 5 ms step = 2.048 ticks per step.
  // The 12-bit steps put a ripple on the estimate (the bandwidth trade-off), so the average
  // over the last second is checked.
  double ticks = 0;
  double sum = 0;
  for (int i = 0; i < 400; i++) {  // 2 s
    f.sample(static_cast<uint32_t>(ticks) % 4096);
    ticks += 2.048;
    if (i >= 200) sum += f.tracker.velocity();
  }
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 36.0f, sum / 200);
}

void test_goes_stale_without_samples() {
  Feeder f;
  f.sample(100);
  for (uint32_t t = 0; t < config::SENSOR_FAULT_MS; t += 5) f.missing();
  TEST_ASSERT_TRUE(f.tracker.fresh(f.now));
  f.missing();
  TEST_ASSERT_FALSE(f.tracker.fresh(f.now));
}

void test_restarts_cleanly_after_a_gap() {
  Feeder f;
  // Spinning, so the observer has a speed.
  double ticks = 0;
  for (int i = 0; i < 400; i++) {
    f.sample(static_cast<uint32_t>(ticks) % 4096);
    ticks += 4.0;
  }
  TEST_ASSERT_TRUE(f.tracker.velocity() > 50.0f);
  // Sensor gone for 1 s; the platform stops meanwhile, a quarter turn further.
  for (int i = 0; i < 200; i++) f.missing();
  const double before = f.tracker.position();
  f.sample((f.tracker.lastRaw() + 1024) % 4096);
  // Accepted despite the big jump, and no speed spike from the gap.
  TEST_ASSERT_FLOAT_WITHIN(1e-6, before + 90.0, f.tracker.position());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, f.tracker.velocity());
  TEST_ASSERT_TRUE(f.tracker.fresh(f.now));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_first_sample_gives_absolute_angle);
  RUN_TEST(test_unwraps_across_zero_both_ways);
  RUN_TEST(test_counts_many_turns);
  RUN_TEST(test_inverted_direction);
  RUN_TEST(test_single_glitch_is_dropped);
  RUN_TEST(test_persistent_jump_is_accepted_after_resync);
  RUN_TEST(test_observer_converges_to_constant_speed);
  RUN_TEST(test_goes_stale_without_samples);
  RUN_TEST(test_restarts_cleanly_after_a_gap);
  return UNITY_END();
}
