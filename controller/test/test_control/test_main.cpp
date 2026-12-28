// Speed loop, ramps, angle profile, and settings validation.

#include <math.h>
#include <unity.h>

#include "config.h"
#include "control.h"
#include "settings.h"

void setUp() {}
void tearDown() {}

// ---------------------------------------------------------------- slew

void test_slew_speeds_up_at_accel_and_slows_at_decel() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, slew(0.0f, 10.0f, 10.0f, 50.0f, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 5.0f, slew(10.0f, 0.0f, 10.0f, 50.0f, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, slew(0.0f, -10.0f, 10.0f, 50.0f, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -5.0f, slew(-10.0f, 0.0f, 10.0f, 50.0f, 0.1f));
}

void test_slew_lands_exactly_on_target() {
  TEST_ASSERT_EQUAL_FLOAT(10.0f, slew(9.95f, 10.0f, 10.0f, 10.0f, 0.1f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, slew(0.3f, 0.0f, 10.0f, 10.0f, 0.1f));
}

void test_slew_reversal_brakes_first() {
  // From +5 towards -5: slowing down (decel) until zero.
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, slew(5.0f, -5.0f, 1.0f, 50.0f, 0.1f));
  // From zero onwards it speeds up again (accel).
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.1f, slew(0.0f, -5.0f, 1.0f, 50.0f, 0.1f));
}

// ---------------------------------------------------------------- angle profile

void test_angle_profile_regions() {
  Tuning t = Tuning::defaults();
  t.posKp = 2.0f;
  t.accel = 20.0f;
  t.maxSpeed = 45.0f;
  // Close: proportional.
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 1.0f, angleProfileSpeed(0.5f, t));
  // Mid: what can still be braked at accel: sqrt(2 * 20 * 30) = 34.6.
  TEST_ASSERT_FLOAT_WITHIN(1e-2, sqrtf(2 * 20 * 30.0f), angleProfileSpeed(30.0f, t));
  // Far: max speed.
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 45.0f, angleProfileSpeed(500.0f, t));
  // Sign follows the error.
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -45.0f, angleProfileSpeed(-500.0f, t));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, angleProfileSpeed(0.0f, t));
}

// ---------------------------------------------------------------- speed loop

void test_speed_loop_output_is_clamped() {
  Tuning t = Tuning::defaults();
  SpeedLoop loop;
  TEST_ASSERT_EQUAL_INT16((int16_t)t.torqueMax, loop.update(1000.0f, 0.0f, 0.005f, t));
  loop.reset();
  TEST_ASSERT_EQUAL_INT16((int16_t)-t.torqueMax, loop.update(-1000.0f, 0.0f, 0.005f, t));
}

void test_speed_loop_integral_does_not_wind_up() {
  Tuning t = Tuning::defaults();
  t.kp = 1.0f;
  t.ki = 10.0f;
  t.kd = 0.0f;
  SpeedLoop loop;
  // Saturated for a long time (platform stuck).
  for (int i = 0; i < 20000; i++) loop.update(100.0f, 0.0f, 0.005f, t);
  TEST_ASSERT_TRUE(loop.iTerm() <= t.torqueMax);
  // The error reverses: the output must come off the limit at once, not after unwinding.
  const int16_t out = loop.update(0.0f, 30.0f, 0.005f, t);
  TEST_ASSERT_TRUE(out < t.torqueMax);
}

void test_speed_loop_feedforward() {
  Tuning t = Tuning::defaults();
  t.kp = t.ki = t.kd = 0.0f;
  t.ks = 10.0f;
  t.kv = 0.5f;
  SpeedLoop loop;
  t.ksBlend = 4.0f;
  // Above ks_blend: full ks plus kv * vref.
  TEST_ASSERT_EQUAL_INT16(15, loop.update(10.0f, 10.0f, 0.005f, t));
  // Below it ks is scaled down, so the platform is not kicked loose from standstill.
  loop.reset();
  const float half = t.ksBlend / 2;
  TEST_ASSERT_EQUAL_INT16((int16_t)lroundf(5.0f + 0.5f * half), loop.update(half, half, 0.005f, t));
  loop.reset();
  TEST_ASSERT_EQUAL_INT16(0, loop.update(0.0f, 0.0f, 0.005f, t));
}

void test_ks_fades_in_at_the_start_only() {
  Tuning t = Tuning::defaults();
  t.kp = t.ki = t.kd = t.kv = t.ka = 0.0f;
  t.ks = 20.0f;
  t.ksBlend = 4.0f;
  SpeedLoop loop;
  TEST_ASSERT_EQUAL_INT16(5, loop.update(1.0f, 0.0f, 0.005f, t));    // starting: a quarter
  TEST_ASSERT_EQUAL_INT16(20, loop.update(5.0f, 0.0f, 0.005f, t));   // past ks_blend: full
  // Slowing down towards the target: full ks stays on, down to standstill.
  TEST_ASSERT_EQUAL_INT16(20, loop.update(0.5f, 0.0f, 0.005f, t));
  TEST_ASSERT_EQUAL_INT16(0, loop.update(0.0f, 0.0f, 0.005f, t));
  // From standstill again, and when reversing: fades in again.
  TEST_ASSERT_EQUAL_INT16(5, loop.update(1.0f, 0.0f, 0.005f, t));
  TEST_ASSERT_EQUAL_INT16(20, loop.update(8.0f, 0.0f, 0.005f, t));
  TEST_ASSERT_EQUAL_INT16(-5, loop.update(-1.0f, 0.0f, 0.005f, t));
}

void test_speed_loop_acceleration_feedforward() {
  Tuning t = Tuning::defaults();
  t.kp = t.ki = t.kd = t.ks = t.kv = 0.0f;
  t.ka = 0.2f;
  SpeedLoop loop;
  // Speeding up at 20 deg/s^2: +4; braking at 20 deg/s^2: -4.
  TEST_ASSERT_EQUAL_INT16(4, loop.update(10.0f, 10.0f, 0.005f, t, 20.0f));
  TEST_ASSERT_EQUAL_INT16(-4, loop.update(10.0f, 10.0f, 0.005f, t, -20.0f));
  TEST_ASSERT_EQUAL_FLOAT(-4.0f, loop.ffTerm());
}

void test_speed_loop_damping_opposes_acceleration() {
  Tuning t = Tuning::defaults();
  t.kp = t.ki = t.ks = t.kv = 0.0f;
  t.kd = 1.0f;
  SpeedLoop loop;
  loop.update(0.0f, 0.0f, 0.01f, t);
  // Measured speed rises 1 deg/s in 10 ms = 100 deg/s^2 -> -100 torque, clamped.
  TEST_ASSERT_EQUAL_INT16((int16_t)-t.torqueMax, loop.update(0.0f, 1.0f, 0.01f, t));
  TEST_ASSERT_TRUE(loop.dTerm() < 0);
}

// ---------------------------------------------------------------- settings

void test_defaults_are_valid() {
  TEST_ASSERT_TRUE(Tuning::defaults().sanitized() == Tuning::defaults());
  TEST_ASSERT_TRUE(Program::defaults().sanitized() == Program::defaults());
}

void test_tuning_is_clamped() {
  Tuning t = Tuning::defaults();
  t.torqueMax = 1e6f;
  t.maxSpeed = -5.0f;
  t.velBandwidthHz = 1000.0f;
  const Tuning s = t.sanitized();
  TEST_ASSERT_EQUAL_FLOAT(config::TORQUE_LIMIT, s.torqueMax);
  TEST_ASSERT_EQUAL_FLOAT(0.1f, s.maxSpeed);
  TEST_ASSERT_EQUAL_FLOAT(config::SENSOR_MAX_BANDWIDTH_HZ, s.velBandwidthHz);
}

void test_trip_speed_stays_above_max_speed() {
  Tuning t = Tuning::defaults();
  t.maxSpeed = 100.0f;
  t.tripSpeed = 50.0f;
  TEST_ASSERT_TRUE(t.sanitized().tripSpeed >= 110.0f);
}

void test_non_finite_tuning_becomes_default() {
  Tuning t = Tuning::defaults();
  t.kp = NAN;
  t.torqueMax = INFINITY;
  t.maxSpeed = -INFINITY;
  const Tuning s = t.sanitized();
  const Tuning d = Tuning::defaults();
  TEST_ASSERT_EQUAL_FLOAT(d.kp, s.kp);
  TEST_ASSERT_EQUAL_FLOAT(d.torqueMax, s.torqueMax);
  TEST_ASSERT_EQUAL_FLOAT(d.maxSpeed, s.maxSpeed);
}

void test_non_finite_program_speed_does_not_become_full_reverse() {
  // Used to clamp NaN to the lower bound, i.e. -SPEED_LIMIT_DPS.
  Program p = Program::defaults();
  p.speed = NAN;
  TEST_ASSERT_EQUAL_FLOAT(config::DEFAULT_SPIN_SPEED_DPS, p.sanitized().speed);
}

void test_program_is_clamped() {
  Program p = Program::defaults();
  p.durationSeconds = 0;
  p.delaySeconds = 0xFFFFFFFF;
  p.cycles = 0xFFFF;
  p.speed = 1e9f;
  const Program s = p.sanitized();
  TEST_ASSERT_EQUAL_UINT32(1, s.durationSeconds);
  TEST_ASSERT_EQUAL_UINT32(config::MAX_SPIN_DELAY_S, s.delaySeconds);
  TEST_ASSERT_EQUAL_UINT16(config::MAX_SPIN_CYCLES, s.cycles);
  TEST_ASSERT_EQUAL_FLOAT(config::SPEED_LIMIT_DPS, s.speed);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_slew_speeds_up_at_accel_and_slows_at_decel);
  RUN_TEST(test_slew_lands_exactly_on_target);
  RUN_TEST(test_slew_reversal_brakes_first);
  RUN_TEST(test_angle_profile_regions);
  RUN_TEST(test_speed_loop_output_is_clamped);
  RUN_TEST(test_speed_loop_integral_does_not_wind_up);
  RUN_TEST(test_speed_loop_feedforward);
  RUN_TEST(test_ks_fades_in_at_the_start_only);
  RUN_TEST(test_speed_loop_acceleration_feedforward);
  RUN_TEST(test_speed_loop_damping_opposes_acceleration);
  RUN_TEST(test_defaults_are_valid);
  RUN_TEST(test_tuning_is_clamped);
  RUN_TEST(test_trip_speed_stays_above_max_speed);
  RUN_TEST(test_non_finite_tuning_becomes_default);
  RUN_TEST(test_non_finite_program_speed_does_not_become_full_reverse);
  RUN_TEST(test_program_is_clamped);
  return UNITY_END();
}
