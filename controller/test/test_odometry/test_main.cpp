// Wheel odometry next to the angle sensor: learning the wheel ratios, telling belt slip from
// wheel slip, running on the wheels when the sensor fails, and a blocked platform.
//
// The simulated platform has a true angle; the sensor reads it through the belt (12-bit),
// each wheel counts hall edges at its own ratio (all count up when it turns the positive way,
// as with the real firmware: see WHEEL_COUNT_SIGN), and the boards report the counts every
// 10 ms, a few ms late.

#include <math.h>
#include <unity.h>

#include "config.h"
#include "hall_timing.h"
#include "odometry.h"
#include "tracking_observer.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr float DT = 0.005f;
constexpr double TRUE_RATIO[4] = {1.151, 1.168, 1.162, 1.143};

struct Sim {
  Odometry odo;
  double angle = 37.0;  // true platform angle, deg
  double vel = 0.0;     // true speed, deg/s
  double belt = 0.0;    // sensor error: it reads angle + belt
  double sensorTurns = 0.0;  // whole turns the sensor lost count of
  double slip[4] = {0, 0, 0, 0};  // extra travel a wheel rolled on its own, deg of platform
  int32_t countOffset[4] = {0, 0, 0, 0};  // counter restarts
  double tyres = 1.0;  // true ratios scaled by this: tyres bigger than the nominal 6.5"
  bool sensorOk = true;
  bool wasOk = true;
  bool boardOk[2] = {true, true};
  uint32_t nowMs = 1000;
  int32_t latched[4] = {0, 0, 0, 0};
  float age = 0.0f;
  TrackingObserver sensorObs;
  double zero = 0.0;  // zero offset, corrected by the odometry

  // Real-world untidiness (off by default).
  int noiseTicks = 0;        // sensor jitter, +- raw ticks
  bool jitteryFrames = false;  // board frames every 10 ms +- 4 ms, sometimes one missing
  uint32_t rng = 12345;
  uint32_t nextFrameMs = 0;

  int random(int lo, int hi) {  // inclusive, deterministic
    rng = rng * 1103515245u + 12345u;
    return lo + (int)((rng >> 16) % (uint32_t)(hi - lo + 1));
  }

  Sim() {
    odo.setBandwidth(5.0f);
    sensorObs.setBandwidth(10.0f);
    sensorObs.reset(sensorReading());
    latch();
  }

  double sensorReading() {
    const double ticks = round((angle + belt) / 360.0 * 4096.0) +
                         (noiseTicks ? random(-noiseTicks, noiseTicks) : 0);
    return ticks * 360.0 / 4096.0 + 360.0 * sensorTurns;
  }

  void latch() {
    for (int i = 0; i < 4; i++) {
      latched[i] = (int32_t)floor((angle + slip[i]) / (TRUE_RATIO[i] * tyres)) + countOffset[i];
    }
    age = 0.003f;  // sampled 3 ms before it arrives
  }

  void calibrate(double error = 1.0) {
    float r[4];
    for (int i = 0; i < 4; i++) r[i] = (float)(TRUE_RATIO[i] * error);
    odo.setRatios(r);
  }

  void step() {
    angle += vel * DT;
    nowMs += 5;
    bool frame = nowMs % 10 == 0;
    if (jitteryFrames) {
      frame = nowMs >= nextFrameMs;
      if (frame) nextFrameMs = nowMs + (random(0, 9) == 0 ? 20 : 10) + random(-1, 1) * 5;
    }
    if (frame) latch();
    else age += DT;

    const double s = sensorReading();
    // Like PositionTracker: the speed estimate restarts when the sensor comes back.
    if (sensorOk && !wasOk) sensorObs.reset(s);
    wasOk = sensorOk;
    sensorObs.update(DT, &s);

    Odometry::Input in;
    in.nowMs = nowMs;
    in.dt = DT;
    in.sensorOk = sensorOk;
    in.sensorPos = s;
    in.sensorVel = sensorObs.velocity();
    for (int i = 0; i < 4; i++) {
      in.wheels[i].valid = boardOk[i / 2];
      in.wheels[i].count = latched[i];
      in.wheels[i].ageS = age;
    }
    odo.update(in);
    zero += odo.takeOffsetCorrection();
  }

  void run(double seconds) {
    for (int i = 0; i < (int)lround(seconds / DT); i++) step();
  }

  // Ramp the true speed to v at a deg/s^2.
  void rampTo(double v, double a) {
    while (fabs(vel - v) > 1e-9) {
      const double d = a * DT;
      vel = fabs(v - vel) <= d ? v : vel + (v > vel ? d : -d);
      step();
    }
  }

  // What the platform shows (as main does it).
  double shown() const { return odo.position() - zero; }
  // How far that is from the truth (the zero was 0 with no belt error at the start).
  double error() const { return shown() - angle; }

  uint32_t wheelSlips() const {
    uint32_t n = 0;
    for (size_t i = 0; i < 4; i++) n += odo.wheel(i).slips;
    return n;
  }
};

}  // namespace

void test_nominal_ratio_from_geometry() {
  // 6.5" wheels on a 28.5 cm radius: 4 * r / R = 1.158 deg per hall count.
  TEST_ASSERT_FLOAT_WITHIN(0.002f, 1.158f, Odometry::nominalRatio());
}

void test_learns_the_wheel_ratios() {
  Sim sim;
  sim.rampTo(30, 60);
  sim.run(20);  // ~1.7 turns
  for (size_t i = 0; i < 4; i++) {
    const Odometry::WheelInfo w = sim.odo.wheel(i);
    TEST_ASSERT_TRUE_MESSAGE(w.calibrated, "calibrated");
    TEST_ASSERT_FLOAT_WITHIN(0.005 * fabs(TRUE_RATIO[i]), TRUE_RATIO[i], w.ratio);
  }
  TEST_ASSERT_EQUAL(4, sim.odo.activeWheels());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_unlearned_wheels_only_stand_in_for_a_lost_sensor() {
  Sim sim;
  sim.rampTo(20, 40);
  sim.run(3);  // < ODO_CALIBRATED_DEG of travel
  TEST_ASSERT_EQUAL(0, sim.odo.activeWheels());
  sim.sensorOk = false;
  sim.step();  // straight on, no step without a position
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  sim.run(3);
  TEST_ASSERT_EQUAL(4, sim.odo.activeWheels());
  for (size_t i = 0; i < 4; i++) {
    TEST_ASSERT_TRUE(sim.odo.wheel(i).nominal);
    TEST_ASSERT_FALSE(sim.odo.wheel(i).calibrated);  // so never saved
  }
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
}

void test_learned_wheels_are_preferred_to_nominal_ones() {
  Sim sim;
  const float r[4] = {(float)TRUE_RATIO[0], NAN, (float)TRUE_RATIO[2], NAN};
  sim.odo.setRatios(r);
  sim.rampTo(20, 40);
  sim.run(1);
  sim.sensorOk = false;
  sim.run(1);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_EQUAL(2, sim.odo.activeWheels());
  TEST_ASSERT_FALSE(sim.odo.wheel(1).nominal);
  TEST_ASSERT_FALSE(sim.odo.wheel(3).nominal);
}

void test_runs_without_a_sensor_from_power_on() {
  Sim sim;
  sim.tyres = 1.01;
  sim.sensorOk = false;
  TEST_ASSERT_TRUE(sim.odo.setRelativePosition(100.0));
  sim.step();
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_TRUE(sim.odo.wheelsReason() == Odometry::WheelsReason::NoSensor);
  TEST_ASSERT_FALSE(sim.odo.absolute());
  TEST_ASSERT_FLOAT_WITHIN(1.0, 100.0, sim.odo.position());
  const double start = sim.angle;
  sim.rampTo(30, 60);
  sim.run(12);  // a turn
  // As exact as the nominal ratio: the tyres are 1 % bigger, the wheels differ by 2 %.
  const double travel = sim.angle - start;
  TEST_ASSERT_FLOAT_WITHIN(0.015 * travel, travel, sim.odo.position() - 100.0);
  TEST_ASSERT_FLOAT_WITHIN(1.5, 30.0, sim.odo.velocity());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  // The zero can be set anywhere while relative.
  TEST_ASSERT_TRUE(sim.odo.setRelativePosition(0.0));
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.odo.position());
  sim.run(1);
  TEST_ASSERT_FLOAT_WITHIN(2.0, 30.0, sim.odo.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.odo.takeFrameShift());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_a_sensor_found_later_makes_positions_absolute() {
  Sim sim;
  sim.sensorOk = false;
  sim.odo.setRelativePosition(0.0);
  sim.rampTo(20, 40);
  sim.run(3);
  const double relative = sim.odo.position();
  sim.sensorOk = true;
  sim.step();
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_TRUE(sim.odo.absolute());
  TEST_ASSERT_FALSE(sim.odo.headingUncertain());
  TEST_ASSERT_FALSE(sim.odo.setRelativePosition(0.0));
  // The jump is reported, the zero offset (the sensor's) is left alone.
  const double shift = sim.odo.takeFrameShift();
  TEST_ASSERT_FLOAT_WITHIN(0.5, sim.odo.position() - relative, shift);
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 0.0, sim.error());
  sim.run(1);
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.odo.takeFrameShift());  // once
}

void test_sensor_back_after_nominal_wheels_keeps_its_angle() {
  // Tyres 3 % off the nominal size, a long outage: the wheels end up well off. The sensor (its
  // belt intact) still knows the angle within a turn; only the turn it lost is taken over.
  Sim sim;
  sim.tyres = 1.03;
  sim.rampTo(30, 60);
  sim.run(2);
  sim.sensorOk = false;
  sim.run(20);  // ~1.7 turns
  TEST_ASSERT_TRUE(fabs(sim.error()) > 5.0);
  sim.sensorTurns = -1;
  sim.sensorOk = true;
  sim.step();
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -360.0, sim.zero);
  TEST_ASSERT_FLOAT_WITHIN(0.5, 0.0, sim.error());
  TEST_ASSERT_FALSE(sim.odo.headingUncertain());
}

void test_no_false_alarms_in_normal_running() {
  Sim sim;
  sim.calibrate(1.003);  // stored ratios slightly off
  sim.run(1);
  // Speed changes, both directions, the top speed, standstill.
  sim.rampTo(90, 120);
  sim.run(10);
  sim.rampTo(180, 360);
  sim.run(5);
  sim.rampTo(-45, 360);
  sim.run(10);
  sim.rampTo(2, 30);
  sim.run(20);
  sim.rampTo(0, 30);
  sim.run(5);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  TEST_ASSERT_EQUAL(0, sim.odo.blockedEvents());
  TEST_ASSERT_FALSE(sim.odo.headingUncertain());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_no_false_alarms_with_noise_and_drift() {
  Sim sim;
  sim.calibrate(1.02);  // tyres 2% off the stored ratios
  sim.noiseTicks = 2;
  sim.jitteryFrames = true;
  sim.run(1);
  for (int round = 0; round < 3; round++) {
    sim.rampTo(120, 240);
    sim.run(6);
    sim.rampTo(-10, 360);
    sim.run(8);
    sim.rampTo(0, 90);
    sim.run(3);
  }
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  TEST_ASSERT_EQUAL(0, sim.odo.blockedEvents());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
  // ...and the ratios have followed the tyres.
  for (size_t i = 0; i < 4; i++) {
    TEST_ASSERT_FLOAT_WITHIN(0.005 * fabs(TRUE_RATIO[i]), TRUE_RATIO[i], sim.odo.wheel(i).ratio);
  }
}

void test_belt_slip_is_corrected() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(5);
  sim.belt -= 6.0;  // the magnet rod jumps back 6 degrees
  sim.run(2);
  TEST_ASSERT_EQUAL(1, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(0.8, -6.0, sim.odo.lastCorrection());
  TEST_ASSERT_FLOAT_WITHIN(0.8, 0.0, sim.error());
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
}

void test_belt_slip_with_stale_ratios_and_noise() {
  // Stored ratios 2% off, a noisy sensor, irregular frames: one slip, corrected once, and
  // no follow-up corrections chasing the drift afterwards.
  Sim sim;
  sim.calibrate(1.02);
  sim.noiseTicks = 4;
  sim.jitteryFrames = true;
  sim.rampTo(30, 60);
  sim.run(2);
  sim.belt -= 5.0;
  sim.run(0.3);
  for (int round = 0; round < 3; round++) {
    sim.rampTo(180, 360);
    sim.run(2);
    sim.rampTo(-10, 360);
    sim.run(3);
    sim.rampTo(0, 90);
    sim.run(1);
  }
  TEST_ASSERT_EQUAL(1, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());
}

void test_gradual_belt_slip_is_corrected() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(5);
  // The magnet lags 5 degrees over 2 s (a quarter of the travel), then grips again.
  for (int i = 0; i < 400; i++) {
    sim.belt -= 5.0 / 400;
    sim.step();
  }
  sim.run(3);
  TEST_ASSERT_GREATER_OR_EQUAL(1, sim.odo.sensorSlips());
  // Spread over 40 degrees of travel, part of it passes as drift: corrected to within ~2 deg.
  TEST_ASSERT_FLOAT_WITHIN(2.2, 0.0, sim.error());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
}

void test_belt_slip_at_rest_after_moving() {
  // The rod slipped during a stop; it shows once the platform stands still.
  Sim sim;
  sim.calibrate();
  sim.rampTo(30, 60);
  sim.run(3);
  sim.rampTo(0, 60);
  sim.belt += 4.0;
  sim.run(2);
  TEST_ASSERT_EQUAL(1, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(0.8, 0.0, sim.error());
}

void test_one_wheel_slipping_is_ignored() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(5);
  sim.slip[2] += 8.0;
  sim.run(2);
  TEST_ASSERT_EQUAL(1, sim.odo.wheel(2).slips);
  TEST_ASSERT_EQUAL(1, sim.wheelSlips());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_both_wheels_of_one_board_slipping_is_ignored() {
  // Two wheels against the sensor and the other two: the sensor wins.
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(5);
  sim.slip[0] += 8.0;
  sim.slip[1] += 8.0;
  sim.run(2);
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(1, sim.odo.wheel(0).slips);
  TEST_ASSERT_EQUAL(1, sim.odo.wheel(1).slips);
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_runs_on_the_wheels_when_the_sensor_fails() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(30, 60);
  sim.run(3);
  sim.sensorOk = false;
  sim.run(0.1);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_TRUE(sim.odo.wheelsReason() == Odometry::WheelsReason::SensorLost);
  TEST_ASSERT_TRUE(sim.odo.ok());
  TEST_ASSERT_FLOAT_WITHIN(1.0, 0.0, sim.error());  // no jump at the hand-over
  sim.run(10);  // 300 degrees on the wheels alone
  TEST_ASSERT_FLOAT_WITHIN(2.0, 0.0, sim.error());
  TEST_ASSERT_FLOAT_WITHIN(2.0, 30.0, sim.odo.velocity());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
}

void test_wheel_slip_while_running_on_the_wheels() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(30, 60);
  sim.run(2);
  sim.sensorOk = false;
  sim.run(2);
  sim.slip[3] += 10.0;  // one wheel spins on: outvoted by the other three
  sim.run(3);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_EQUAL(1, sim.odo.wheel(3).slips);
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());
}

void test_takes_the_sensor_back_when_it_returns() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(30, 60);
  sim.run(3);
  sim.sensorOk = false;
  sim.run(8);  // 240 degrees: the real sensor would come back a turn off
  sim.sensorTurns = -1;
  sim.sensorOk = true;
  const double before = sim.error();
  sim.run(0.05);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_FLOAT_WITHIN(1.5, before, sim.error());  // continuous: the lost turn is absorbed
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
}

void test_a_slipping_belt_hands_over_to_the_wheels_and_back() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(3);
  for (int i = 0; i < config::ODO_SLIP_STORM_COUNT; i++) {
    sim.belt -= 5.0;
    sim.run(1.5);
  }
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_TRUE(sim.odo.wheelsReason() == Odometry::WheelsReason::SensorSlipping);
  TEST_ASSERT_TRUE(sim.odo.headingUncertain());
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());

  // Still slipping now and then: stays on the wheels.
  sim.run(5);
  sim.belt -= 5.0;
  sim.run(7);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);

  // Grips again: after ODO_SENSOR_TRUST_MS of agreement, back to the sensor.
  sim.run(config::ODO_SENSOR_TRUST_MS / 1000.0 + 1);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Sensor);
  TEST_ASSERT_FLOAT_WITHIN(2.0, 0.0, sim.error());
  TEST_ASSERT_TRUE(sim.odo.headingUncertain());  // until the zero is set again
  sim.odo.clearHeadingUncertain();
  TEST_ASSERT_FALSE(sim.odo.headingUncertain());
}

void test_blocked_platform() {
  Sim sim;
  sim.calibrate();
  sim.run(1);
  // The platform is stuck; the wheels spin at 20 deg/s worth of travel.
  const double start = sim.angle;
  double spun = 0.0;
  bool seen = false;
  while (spun < 30.0 && !seen) {
    for (int w = 0; w < 4; w++) sim.slip[w] += 20.0 * DT;
    spun += 20.0 * DT;
    sim.step();
    seen = sim.odo.blocked();
  }
  TEST_ASSERT_TRUE(seen);
  TEST_ASSERT_TRUE(spun < 10.0);  // caught within a few degrees of spinning
  TEST_ASSERT_EQUAL(1, sim.odo.blockedEvents());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  // Motors cut: the wheels stop. Nothing is blamed on the sensor afterwards either, also not
  // once the platform turns again.
  sim.run(2);
  sim.rampTo(20, 40);
  sim.run(3);
  TEST_ASSERT_EQUAL(1, sim.odo.blockedEvents());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
  TEST_ASSERT_TRUE(sim.angle > start);
}

void test_blocked_at_a_crawl() {
  // Spinning at 0.5 deg/s is normal, and must not look blocked.
  Sim sim;
  sim.calibrate();
  sim.noiseTicks = 1;
  sim.rampTo(0.5, 1);
  sim.run(60);
  TEST_ASSERT_EQUAL(0, sim.odo.blockedEvents());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
}

void test_big_sudden_belt_slip_is_not_blocked() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(3);
  sim.belt -= 12.0;
  sim.run(2);
  TEST_ASSERT_EQUAL(0, sim.odo.blockedEvents());
  TEST_ASSERT_EQUAL(1, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(0.8, 0.0, sim.error());
}

void test_relearns_a_wrong_stored_ratio() {
  Sim sim;
  float r[4];
  for (int i = 0; i < 4; i++) r[i] = (float)TRUE_RATIO[i];
  r[1] = -r[1];  // e.g. the boards were swapped round
  sim.odo.setRatios(r);
  sim.rampTo(30, 60);
  sim.run(30);
  const Odometry::WheelInfo w = sim.odo.wheel(1);
  TEST_ASSERT_TRUE(w.calibrated);
  TEST_ASSERT_FLOAT_WITHIN(0.01 * fabs(TRUE_RATIO[1]), TRUE_RATIO[1], w.ratio);
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, sim.zero);
}

void test_one_board_is_enough_for_wheel_mode() {
  Sim sim;
  sim.calibrate();
  sim.boardOk[1] = false;
  sim.rampTo(20, 40);
  sim.run(2);
  sim.sensorOk = false;
  sim.run(3);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_FLOAT_WITHIN(1.5, 0.0, sim.error());
  sim.boardOk[0] = false;  // and then that one goes too
  sim.run(0.1);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::None);
}

// One board, sensor gone: two wheels that can't outvote each other.
Sim twoWheelsOnly() {
  Sim sim;
  sim.calibrate();
  sim.boardOk[1] = false;
  sim.rampTo(20, 40);
  sim.run(2);
  sim.sensorOk = false;
  sim.run(0.5);
  return sim;
}

void test_a_jumping_wheel_of_two_is_left_out() {
  // 5 deg: each wheel 2.5 off the middle, so neither agrees with it, yet short of a slip.
  Sim sim = twoWheelsOnly();
  Sim same = sim;  // the same run without the jump
  sim.slip[0] += 5.0;
  sim.run(2);
  same.run(2);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_FLOAT_WITHIN(0.3, same.error(), sim.error());
  TEST_ASSERT_FLOAT_WITHIN(2.0, 20.0, sim.odo.velocity());
}

void test_two_wheels_that_drift_apart_still_move() {
  // One wheel keeps slipping, 10 % of the travel: after ~50 deg the two are more than
  // 2 * ODO_AGREE_DEG apart, and agree again once the slip check re-anchors them.
  Sim sim = twoWheelsOnly();
  Sim same = sim;
  for (int i = 0; i < 1200; i++) {  // 6 s, 120 deg
    sim.slip[0] += 0.10 * sim.vel * DT;
    sim.step();
    same.step();
    TEST_ASSERT_FLOAT_WITHIN(10.0, 20.0, sim.odo.velocity());  // dips, never stalls
  }
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  // Two can't tell which one slipped: up to half the 12 deg of drift.
  TEST_ASSERT_FLOAT_WITHIN(6.0, same.error(), sim.error());
}

void test_one_board_jumping_on_the_wheels_is_left_out() {
  // Two against two with the sensor gone: the pair that jumped doesn't move the position.
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(2);
  sim.sensorOk = false;
  sim.run(0.5);
  Sim same = sim;
  sim.slip[0] += 5.0;
  sim.slip[1] += 5.0;
  sim.run(2);
  same.run(2);
  TEST_ASSERT_TRUE(sim.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_FLOAT_WITHIN(0.3, same.error(), sim.error());
}

void test_board_reconnect_with_restarted_counters() {
  Sim sim;
  sim.calibrate();
  sim.rampTo(20, 40);
  sim.run(2);
  sim.boardOk[0] = false;
  sim.run(1);
  sim.countOffset[0] = -12345;  // the board rebooted
  sim.countOffset[1] = 777;
  sim.boardOk[0] = true;
  sim.run(3);
  TEST_ASSERT_EQUAL(0, sim.wheelSlips());
  TEST_ASSERT_EQUAL(0, sim.odo.sensorSlips());
  TEST_ASSERT_EQUAL(4, sim.odo.activeWheels());
}

void test_stored_ratios_are_checked() {
  Odometry odo;
  const float r[4] = {1.16f, NAN, 5.0f, -0.0f};
  odo.setRatios(r);
  TEST_ASSERT_TRUE(odo.wheel(0).calibrated);
  TEST_ASSERT_FALSE(odo.wheel(1).calibrated);
  TEST_ASSERT_FALSE(odo.wheel(2).calibrated);
  TEST_ASSERT_FALSE(odo.wheel(3).calibrated);
  odo.resetCalibration();
  TEST_ASSERT_FALSE(odo.wheel(0).calibrated);
}


// ---------------------------------------------------------------- timed hall edges

namespace {

// Spread (standard deviation) of the wheel speed estimate at a steady 10 deg/s without the
// sensor, the boards sending edge times (timed) or not. The boards stamp edges on their 62.5
// us tick and send a frame every 10 ms; the wheels' counts step at different moments.
double wheelSpeedSpread(bool timed, size_t timedBoards = 2) {
  constexpr double SUB = 0.0001;
  constexpr double TICK = 1.0 / 16000.0;
  Odometry odo;
  odo.setBandwidth(10.0f);  // capped
  HallTiming ht[4];
  const double v = 10.0;
  double angle = 0.0, t = 0.0;
  int32_t count[4], sent[4];
  double edgeTick[4], sampleT = 0.0;
  for (int i = 0; i < 4; i++) {
    count[i] = sent[i] = (int32_t)floor((angle + 0.3 * i) / TRUE_RATIO[i]);
    edgeTick[i] = -1.0;
  }
  double sum = 0.0, sum2 = 0.0;
  int n = 0;
  for (int step = 0; step < 4000; step++) {  // 20 s
    for (int j = 0; j < 50; j++) {
      angle += v * SUB;
      t += SUB;
      for (int i = 0; i < 4; i++) {
        const int32_t c = (int32_t)floor((angle + 0.3 * i) / TRUE_RATIO[i]);
        if (c != count[i]) {
          count[i] = c;
          edgeTick[i] = floor(t / TICK);
        }
      }
    }
    if (step % 2 == 0) {
      const double tick = floor(t / TICK);
      sampleT = tick * TICK;
      for (int i = 0; i < 4; i++) {
        sent[i] = count[i];
        ht[i].update(sent[i], sampleT, edgeTick[i] < 0 ? -1.0 : (tick - edgeTick[i]) * TICK);
      }
    }
    Odometry::Input in;
    in.nowMs = 1000 + (uint32_t)(t * 1000);
    in.dt = DT;
    for (int i = 0; i < 4; i++) {
      in.wheels[i].valid = true;
      in.wheels[i].count = sent[i];
      in.wheels[i].ageS = (float)(t - sampleT);
      in.wheels[i].timed = timed && (size_t)(i / 2) < timedBoards;
      in.wheels[i].frac = ht[i].fraction(t);
    }
    odo.update(in);
    if (t > 10.0) {
      const double e = odo.velocity() - v;
      sum += e;
      sum2 += e * e;
      n++;
    }
  }
  TEST_ASSERT_TRUE(odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_EQUAL(timed && timedBoards == 2, odo.timed());
  const double mean = sum / n;
  return sqrt(sum2 / n - mean * mean);
}

}  // namespace

void test_timed_edges_steady_the_wheel_speed_at_low_speed() {
  const double coarse = wheelSpeedSpread(false);
  const double timed = wheelSpeedSpread(true);
  // Counts alone: ~1.2 deg steps, the speed swings by most of a deg/s. Timed: steady (the
  // speed estimate may even be quicker, ODO_MAX_BANDWIDTH_TIMED_HZ).
  TEST_ASSERT_GREATER_THAN_FLOAT(0.5f, (float)coarse);
  TEST_ASSERT_LESS_THAN_FLOAT(0.05f, (float)timed);
}

void test_one_board_untimed_uses_the_slow_estimate() {
  // A board with older firmware: its wheels are moved on by the speed, as before, and the
  // speed estimate stays at the bandwidth for coarse counts. Still no worse than all coarse.
  const double mixed = wheelSpeedSpread(true, 1);
  const double coarse = wheelSpeedSpread(false);
  TEST_ASSERT_LESS_THAN_FLOAT((float)(coarse * 1.1), (float)mixed);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_nominal_ratio_from_geometry);
  RUN_TEST(test_learns_the_wheel_ratios);
  RUN_TEST(test_unlearned_wheels_only_stand_in_for_a_lost_sensor);
  RUN_TEST(test_learned_wheels_are_preferred_to_nominal_ones);
  RUN_TEST(test_runs_without_a_sensor_from_power_on);
  RUN_TEST(test_a_sensor_found_later_makes_positions_absolute);
  RUN_TEST(test_sensor_back_after_nominal_wheels_keeps_its_angle);
  RUN_TEST(test_no_false_alarms_in_normal_running);
  RUN_TEST(test_no_false_alarms_with_noise_and_drift);
  RUN_TEST(test_belt_slip_is_corrected);
  RUN_TEST(test_belt_slip_with_stale_ratios_and_noise);
  RUN_TEST(test_gradual_belt_slip_is_corrected);
  RUN_TEST(test_belt_slip_at_rest_after_moving);
  RUN_TEST(test_one_wheel_slipping_is_ignored);
  RUN_TEST(test_both_wheels_of_one_board_slipping_is_ignored);
  RUN_TEST(test_runs_on_the_wheels_when_the_sensor_fails);
  RUN_TEST(test_wheel_slip_while_running_on_the_wheels);
  RUN_TEST(test_takes_the_sensor_back_when_it_returns);
  RUN_TEST(test_a_slipping_belt_hands_over_to_the_wheels_and_back);
  RUN_TEST(test_blocked_platform);
  RUN_TEST(test_blocked_at_a_crawl);
  RUN_TEST(test_big_sudden_belt_slip_is_not_blocked);
  RUN_TEST(test_relearns_a_wrong_stored_ratio);
  RUN_TEST(test_one_board_is_enough_for_wheel_mode);
  RUN_TEST(test_a_jumping_wheel_of_two_is_left_out);
  RUN_TEST(test_two_wheels_that_drift_apart_still_move);
  RUN_TEST(test_one_board_jumping_on_the_wheels_is_left_out);
  RUN_TEST(test_board_reconnect_with_restarted_counters);
  RUN_TEST(test_stored_ratios_are_checked);
  RUN_TEST(test_timed_edges_steady_the_wheel_speed_at_low_speed);
  RUN_TEST(test_one_board_untimed_uses_the_slow_estimate);
  return UNITY_END();
}
