// Motion: modes, safety checks, spin program, and closed-loop runs against a simulated
// platform.

#include <math.h>
#include <unity.h>

#include "config.h"
#include "motion.h"
#include "odometry.h"
#include "position_tracker.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr uint32_t STEP_MS = 5;
constexpr float DT = STEP_MS / 1000.0f;

// Motion fed with a hand-set sensor reading.
struct Rig {
  Motion m;
  Motion::Input in{1000, DT, 0.0, 0.0f, /*sensorOk=*/true, /*boardConnected=*/true,
                   /*blocked=*/false};

  Rig() { m.begin(Tuning::defaults(), Program::defaults(), in.nowMs); }

  int16_t step(int n = 1) {
    int16_t out = 0;
    for (int i = 0; i < n; i++) {
      in.nowMs += STEP_MS;
      out = m.update(in);
    }
    return out;
  }
  void runMs(uint32_t ms) { step(ms / STEP_MS); }
};

// A platform on two hoverboards, crudely: inertia, Coulomb and viscous friction, and the
// command smoothing of the hoverboard firmware (~50 ms). The angle is measured like the real
// sensor (12-bit raw angle through PositionTracker), so the tests include the observer lag.
struct Platform {
  float gain = 2.0f;        // deg/s^2 per torque unit (negative: sensor counts the wrong way)
  float coulomb = 10.0f;    // deg/s^2
  float viscous = 0.5f;     // 1/s
  float boardLag = 0.05f;   // s
  bool boardsConnected = true;

  double pos = 0.0;  // deg
  double vel = 0.0;  // deg/s
  float applied = 0.0f;

  PositionTracker tracker{360.0 / 4096};
  Motion m;

  // Optional wheel odometry, wired up like main.cpp does it.
  bool useOdometry = false;
  Odometry odo;
  bool sensorWorks = true;
  bool stuck = false;        // platform blocked: the wheels spin on the spot
  double wheelSpin = 0.0;    // travel the wheels made on the spot, deg of platform
  double zero = 0.0;
  int32_t counts[4] = {0, 0, 0, 0};
  uint32_t now = 1000;
  int16_t lastTorque = 0;
  int16_t maxTorque = 0;     // largest |torque| since resetStats()
  double maxVel = 0.0;       // largest |vel| since resetStats()

  // learnedWheels: the wheel ratios are known (else the odometry starts at the nominal ones).
  explicit Platform(const Tuning& t = Tuning::defaults(), bool learnedWheels = true) {
    tracker.setBandwidth(t.velBandwidthHz);
    odo.setBandwidth(t.velBandwidthHz);
    const float ratios[4] = {1.16f, 1.16f, 1.15f, 1.17f};
    if (learnedWheels) odo.setRatios(ratios);
    m.begin(t, Program::defaults(), now);
    step();  // first sensor reading
  }

  void physics(int16_t torque) {
    const float cmd = boardsConnected ? torque : 0.0f;
    applied += (cmd - applied) * DT / boardLag;
    const double drive = gain * applied;
    if (stuck) {
      vel = 0.0;
      wheelSpin += 0.2 * applied * DT;  // spinning tyres
      return;
    }
    if (fabs(vel) < 1e-3 && fabs(drive) <= coulomb) {
      vel = 0.0;  // stuck
      return;
    }
    const double friction = vel > 0 ? coulomb : (vel < 0 ? -coulomb : (drive > 0 ? coulomb : -coulomb));
    const double newVel = vel + (drive - friction - viscous * vel) * DT;
    // Friction stops the platform, it doesn't reverse it.
    vel = (vel != 0 && newVel * vel < 0 && fabs(drive) <= coulomb) ? 0.0 : newVel;
    pos += vel * DT;
  }

  void step() {
    now += STEP_MS;
    double turns = pos / 360.0;
    double frac = turns - floor(turns);
    uint16_t raw = static_cast<uint16_t>(frac * 4096) % 4096;
    tracker.update(now, DT, sensorWorks ? &raw : nullptr);
    if (useOdometry) {
      const double ratios[4] = {1.16, 1.16, 1.15, 1.17};
      if (now % 10 == 0) {
        for (int i = 0; i < 4; i++) counts[i] = (int32_t)floor((pos + wheelSpin) / ratios[i]);
      }
      Odometry::Input oi;
      oi.nowMs = now;
      oi.dt = DT;
      oi.sensorOk = tracker.fresh(now);
      oi.sensorPos = tracker.position();
      oi.sensorVel = tracker.velocity();
      for (int i = 0; i < 4; i++) {
        oi.wheels[i].valid = boardsConnected;
        oi.wheels[i].count = counts[i];
        oi.wheels[i].ageS = 0.005f;
      }
      odo.update(oi);
      zero += odo.takeOffsetCorrection();
      const double shift = odo.takeFrameShift();
      if (shift != 0.0) m.shiftPosition(-shift);
    }
    const Motion::Input in = useOdometry
        ? Motion::Input{now, DT, odo.position() - zero, odo.velocity(), odo.ok(), boardsConnected,
                        odo.blocked()}
        : Motion::Input{now, DT, tracker.position(), tracker.velocity(), tracker.fresh(now),
                        boardsConnected, /*blocked=*/false};
    lastTorque = m.update(in);
    if (abs(lastTorque) > maxTorque) maxTorque = abs(lastTorque);
    if (fabs(vel) > maxVel) maxVel = fabs(vel);
    physics(lastTorque);
  }

  void runMs(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += STEP_MS) step();
  }
  void resetStats() {
    maxTorque = 0;
    maxVel = 0;
  }
  // Keep the manual-mode watchdog fed, like an open web page does.
  void runMsWithClient(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += STEP_MS) {
      if (t % 1000 == 0) m.feedWatchdog(now);
      step();
    }
  }
};

}  // namespace

// ================================================================ unit behaviour

void test_idle_sends_nothing() {
  Rig r;
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
  TEST_ASSERT_EQUAL_INT16(0, r.step(10));
}

void test_speed_mode_pushes_towards_the_target() {
  Rig r;
  TEST_ASSERT_TRUE(r.m.setSpeed(20.0f, r.in.nowMs));
  TEST_ASSERT_TRUE(r.step(100) > 0);
  r.m.setSpeed(-20.0f, r.in.nowMs);
  TEST_ASSERT_TRUE(r.step(400) < 0);
}

void test_speed_is_capped_at_max_speed() {
  Rig r;
  r.m.setSpeed(1e6f, r.in.nowMs);
  TEST_ASSERT_EQUAL_FLOAT(Tuning::defaults().maxSpeed, r.m.manualSpeed());
}

void test_non_finite_commands_are_refused() {
  Rig r;
  r.step();
  TEST_ASSERT_FALSE(r.m.setSpeed(NAN, r.in.nowMs));
  TEST_ASSERT_FALSE(r.m.setTorque(INFINITY, r.in.nowMs));
  TEST_ASSERT_FALSE(r.m.goToAngle(NAN, Motion::Direction::Shortest));
  TEST_ASSERT_FALSE(r.m.moveBy(-INFINITY));
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
}

void test_manual_watchdog_stops_speed_mode() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.runMs(config::MANUAL_WATCHDOG_MS - 100);
  TEST_ASSERT_EQUAL(Motion::Mode::Speed, r.m.mode());
  r.runMs(200);
  TEST_ASSERT_NOT_EQUAL(Motion::Mode::Speed, r.m.mode());
}

void test_manual_watchdog_is_fed_by_pings() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  for (int i = 0; i < 20; i++) {
    r.m.feedWatchdog(r.in.nowMs);
    r.runMs(1000);
  }
  TEST_ASSERT_EQUAL(Motion::Mode::Speed, r.m.mode());
}

void test_manual_watchdog_releases_torque_mode() {
  Rig r;
  r.m.setTorque(30.0f, r.in.nowMs);
  TEST_ASSERT_EQUAL_INT16(30, r.step());
  r.runMs(config::MANUAL_WATCHDOG_MS + 100);
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
  TEST_ASSERT_EQUAL_INT16(0, r.step());
}

void test_sensor_loss_trips_closed_loop() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.step(10);
  r.in.sensorOk = false;
  TEST_ASSERT_EQUAL_INT16(0, r.step());
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
  TEST_ASSERT_EQUAL(Motion::Fault::Sensor, r.m.fault());
}

void test_torque_mode_needs_no_sensor() {
  Rig r;
  r.in.sensorOk = false;
  r.m.setTorque(25.0f, r.in.nowMs);
  TEST_ASSERT_EQUAL_INT16(25, r.step(10));
  TEST_ASSERT_EQUAL(Motion::Fault::None, r.m.fault());
}

void test_overspeed_trips() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.step(10);
  r.in.velocity = Tuning::defaults().tripSpeed + 1.0f;
  TEST_ASSERT_EQUAL_INT16(0, r.step());
  TEST_ASSERT_EQUAL(Motion::Fault::Overspeed, r.m.fault());
}

void test_blocked_platform_trips() {
  Rig r;
  r.m.setTorque(30.0f, r.in.nowMs);  // also in open-loop torque mode
  TEST_ASSERT_EQUAL_INT16(30, r.step());
  r.in.blocked = true;
  TEST_ASSERT_EQUAL_INT16(0, r.step());
  TEST_ASSERT_EQUAL(Motion::Fault::Blocked, r.m.fault());
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
  // Idle stays idle while the flag is still up; a new command clears the fault.
  r.step(5);
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
  r.in.blocked = false;
  r.m.setSpeed(5.0f, r.in.nowMs);
  r.step();
  TEST_ASSERT_EQUAL(Motion::Fault::None, r.m.fault());
}

void test_acceleration_feedforward_follows_the_ramp() {
  Tuning t = Tuning::defaults();
  t.kp = t.ki = t.kd = t.ks = t.kv = 0.0f;
  t.ka = 1.0f;
  Rig r;
  r.m.setTuning(t);
  r.m.setSpeed(20.0f, r.in.nowMs);
  // Ramping up at accel: the torque is ka * accel.
  TEST_ASSERT_INT16_WITHIN(1, (int16_t)lroundf(t.accel), r.step(20));
  // Once at speed the setpoint is flat: no acceleration torque.
  r.runMs(3000);
  TEST_ASSERT_EQUAL_INT16(0, r.step());
}

void test_speeding_up_against_the_torque_trips() {
  Rig r;
  r.m.setSpeed(20.0f, r.in.nowMs);
  r.step(100);  // positive torque now
  for (float v = -4.0f; v > -80.0f && r.m.fault() == Motion::Fault::None; v -= 0.5f) {
    r.in.velocity = v;
    r.step();
  }
  TEST_ASSERT_EQUAL(Motion::Fault::Direction, r.m.fault());
}

void test_braking_against_the_torque_does_not_trip() {
  Rig r;
  r.in.velocity = 40.0f;
  r.m.setSpeed(-20.0f, r.in.nowMs);
  // The platform slows down while the torque pulls the other way.
  for (float v = 40.0f; v > 0.0f; v -= 0.2f) {
    r.in.velocity = v;
    r.step();
  }
  TEST_ASSERT_EQUAL(Motion::Fault::None, r.m.fault());
}

void test_speeding_up_again_after_slowing_down_trips() {
  // Opposing at 20, slowing to 10, then speeding up to 16: that is speeding up against the
  // torque by more than RUNAWAY_SPEEDUP_DPS, even though it never got faster than at first.
  Rig r;
  r.m.setSpeed(-30.0f, r.in.nowMs);
  r.step(400);  // negative torque
  float v = 20.0f;
  for (; v > 10.0f; v -= 0.5f) {
    r.in.velocity = v;
    r.step();
  }
  for (; v < 40.0f && r.m.fault() == Motion::Fault::None; v += 0.1f) {
    r.in.velocity = v;
    r.step();
  }
  TEST_ASSERT_EQUAL(Motion::Fault::Direction, r.m.fault());
  TEST_ASSERT_TRUE(v < 20.0f);  // tripped once the hold time was over, not much later
}

void test_overshoot_of_the_speed_loop_does_not_trip() {
  // Recorded on the wheels (no angle sensor): the measured speed swings +-7 deg/s around the
  // setpoint at ~2 Hz, and the torque reverses on every swing while the lagging measured speed
  // still rises. No runaway.
  Rig r;
  r.m.setSpeed(25.0f, r.in.nowMs);
  for (int i = 0; i < 600; i++) {  // ramp up, the platform following the setpoint (a bit behind)
    r.in.velocity = 0.9f * r.m.speedRef();
    r.step();
  }
  for (int i = 0; i < 1000; i++) {  // 5 s
    if (i % 200 == 0) r.m.feedWatchdog(r.in.nowMs);  // the web page is open
    r.in.velocity = 25.0f + 7.0f * sinf(2.0f * 3.14159265f * 2.0f * i * DT);
    r.step();
  }
  TEST_ASSERT_EQUAL(Motion::Fault::None, r.m.fault());
}

void test_next_command_clears_a_fault() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.in.sensorOk = false;
  r.step();
  TEST_ASSERT_EQUAL(Motion::Fault::Sensor, r.m.fault());
  r.in.sensorOk = true;
  r.m.setSpeed(10.0f, r.in.nowMs);
  TEST_ASSERT_EQUAL(Motion::Fault::None, r.m.fault());
}

void test_stop_without_sensor_releases_at_once() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.step(10);
  r.in.sensorOk = false;
  r.m.update(r.in);  // trips anyway; make sure stop() is safe in that state too
  r.m.stop();
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
}

void test_stop_brakes_then_releases() {
  Rig r;
  r.m.setSpeed(10.0f, r.in.nowMs);
  r.runMs(2000);
  r.m.stop();
  TEST_ASSERT_EQUAL(Motion::Mode::Stopping, r.m.mode());
  r.runMs(2000);  // velocity input is 0: settles after STOP_SETTLE_MS
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, r.m.mode());
}

void test_goto_directions() {
  Rig r;
  r.in.position = 350.0;
  r.step();
  r.m.goToAngle(10.0f, Motion::Direction::Shortest);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 370.0, r.m.targetPosition());
  r.m.goToAngle(10.0f, Motion::Direction::Positive);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 370.0, r.m.targetPosition());
  r.m.goToAngle(10.0f, Motion::Direction::Negative);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 10.0, r.m.targetPosition());

  r.in.position = -710.0;  // two turns back, at 10 degrees
  r.step();
  r.m.goToAngle(350.0f, Motion::Direction::Shortest);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -730.0, r.m.targetPosition());
  r.m.goToAngle(350.0f, Motion::Direction::Positive);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -370.0, r.m.targetPosition());
}

void test_goto_needs_the_sensor() {
  Rig r;
  r.in.sensorOk = false;
  r.step();
  TEST_ASSERT_FALSE(r.m.goToAngle(90.0f, Motion::Direction::Shortest));
  TEST_ASSERT_FALSE(r.m.moveBy(10.0f));
}

void test_relative_moves_add_up() {
  Rig r;
  r.in.position = 100.0;
  r.step();
  r.m.moveBy(10.0f);
  r.step();
  r.m.moveBy(10.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 120.0, r.m.targetPosition());
}

void test_angle_hold_releases_and_reengages() {
  Rig r;
  r.step();
  r.m.moveBy(10.0f);
  r.in.position = 10.1;  // arrived (tolerance 0.5)
  TEST_ASSERT_EQUAL_INT16(0, r.step());
  TEST_ASSERT_TRUE(r.m.atTarget());
  TEST_ASSERT_TRUE(r.m.released());
  r.in.position = 10.8;  // nudged, but within 2x tolerance: stays released
  TEST_ASSERT_EQUAL_INT16(0, r.step());
  r.in.position = 12.0;  // pushed off: pulls back
  r.step(50);
  TEST_ASSERT_FALSE(r.m.atTarget());
  TEST_ASSERT_TRUE(r.m.torque() < 0);
}

void test_zero_shift_moves_the_target() {
  Rig r;
  r.in.position = 50.0;
  r.step();
  r.m.moveBy(10.0f);
  r.m.shiftPosition(50.0);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 10.0, r.m.targetPosition());
}

void test_program_phases_and_cycles() {
  Rig r;
  Program p = Program::defaults();
  p.delaySeconds = 2;
  p.durationSeconds = 3;
  p.cycles = 2;
  p.speed = 10.0f;
  r.m.setProgram(p);
  r.m.startProgram(r.in.nowMs);
  TEST_ASSERT_EQUAL(Motion::Phase::Waiting, r.m.phase());
  r.runMs(2100);
  TEST_ASSERT_EQUAL(Motion::Phase::Spinning, r.m.phase());
  TEST_ASSERT_EQUAL_FLOAT(10.0f, r.m.speedTarget());
  r.runMs(3000);
  TEST_ASSERT_EQUAL(Motion::Phase::Waiting, r.m.phase());
  TEST_ASSERT_EQUAL_UINT16(1, r.m.completedCycles());
  r.runMs(5000);
  TEST_ASSERT_EQUAL(Motion::Phase::Done, r.m.phase());
  TEST_ASSERT_EQUAL_UINT16(2, r.m.completedCycles());
  // The program is not stopped by the manual watchdog.
  TEST_ASSERT_EQUAL(Motion::Mode::Program, r.m.mode());
}

void test_program_remaining_time() {
  Rig r;
  Program p = Program::defaults();
  p.delaySeconds = 10;
  r.m.setProgram(p);
  r.m.startProgram(r.in.nowMs);
  r.runMs(4000);
  TEST_ASSERT_UINT32_WITHIN(10, 6000, r.m.phaseRemainingMs(r.in.nowMs));
}

void test_autostart_program_runs_without_boards_at_boot() {
  // At power-on the hoverboards are not connected yet: the program must not fault.
  Motion m;
  Program p = Program::defaults();
  p.autostart = true;
  m.begin(Tuning::defaults(), p, 0);
  Motion::Input in{0, DT, 0.0, 0.0f, true, false, false};
  for (int i = 0; i < 200; i++) {
    in.nowMs += STEP_MS;
    TEST_ASSERT_EQUAL_INT16(0, m.update(in));
  }
  TEST_ASSERT_EQUAL(Motion::Mode::Program, m.mode());
  TEST_ASSERT_EQUAL(Motion::Fault::None, m.fault());
}

void test_no_board_pauses_without_wind_up() {
  Rig r;
  r.m.setSpeed(20.0f, r.in.nowMs);
  r.in.boardConnected = false;
  for (int i = 0; i < 400; i++) {
    r.m.feedWatchdog(r.in.nowMs);
    TEST_ASSERT_EQUAL_INT16(0, r.step());
  }
  TEST_ASSERT_TRUE(r.m.paused());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, r.m.speedLoop().iTerm());
  // Back: the ramp restarts from the measured speed (0), not from 20.
  r.in.boardConnected = true;
  r.step();
  TEST_ASSERT_FALSE(r.m.paused());
  TEST_ASSERT_TRUE(r.m.speedRef() < 1.0f);
}

// ================================================================ closed loop (simulated)

void test_sim_speed_mode_reaches_and_holds_speed() {
  Platform p;
  p.m.setSpeed(20.0f, p.now);
  p.runMsWithClient(10000);
  TEST_ASSERT_FLOAT_WITHIN(1.0, 20.0, p.vel);
  TEST_ASSERT_TRUE(p.maxVel < 20.0 * 1.2);  // little overshoot
  TEST_ASSERT_EQUAL(Motion::Fault::None, p.m.fault());
}

void test_sim_angle_move_arrives_and_lets_go() {
  Platform p;
  const double start = p.pos;
  p.m.moveBy(90.0f);
  p.runMs(15000);
  TEST_ASSERT_TRUE(p.m.atTarget());
  TEST_ASSERT_EQUAL_INT16(0, p.lastTorque);
  TEST_ASSERT_FLOAT_WITHIN(2 * Tuning::defaults().posTolerance, start + 90.0, p.pos);
  TEST_ASSERT_TRUE(p.maxVel <= Tuning::defaults().maxSpeed * 1.1);
}

void test_sim_stop_brakes_to_standstill() {
  Platform p;
  p.m.setSpeed(30.0f, p.now);
  p.runMsWithClient(5000);
  p.m.stop();
  p.runMs(3000);
  TEST_ASSERT_EQUAL(Motion::Mode::Idle, p.m.mode());
  TEST_ASSERT_EQUAL(Motion::Fault::None, p.m.fault());
  TEST_ASSERT_FLOAT_WITHIN(0.5, 0.0, p.vel);
}

void test_sim_wrong_sensor_direction_trips() {
  Platform p;
  p.gain = -p.gain;  // what SENSOR_INVERT set wrongly looks like
  p.m.setSpeed(20.0f, p.now);
  p.runMsWithClient(5000);
  TEST_ASSERT_EQUAL(Motion::Fault::Direction, p.m.fault());
  // Trips at RUNAWAY_MIN_DPS + RUNAWAY_FAST_SPEEDUP_DPS, then coasts a little further.
  TEST_ASSERT_TRUE(p.maxVel < 25.0);
}

void test_sim_speed_holds_on_the_wheels_when_the_sensor_fails() {
  Platform p;
  p.useOdometry = true;
  p.m.setSpeed(20.0f, p.now);
  p.runMsWithClient(8000);
  p.sensorWorks = false;
  p.runMsWithClient(10000);
  TEST_ASSERT_TRUE(p.odo.source() == Odometry::Source::Wheels);
  TEST_ASSERT_EQUAL(Motion::Fault::None, p.m.fault());
  TEST_ASSERT_EQUAL(Motion::Mode::Speed, p.m.mode());
  TEST_ASSERT_FLOAT_WITHIN(2.0, 20.0, p.vel);
  // And an angle move still arrives, on the wheels alone (to within a hall count or two).
  p.m.stop();
  p.runMs(4000);
  const double start = p.pos;
  TEST_ASSERT_TRUE(p.m.moveBy(45.0f));
  p.runMs(15000);
  TEST_ASSERT_TRUE(p.m.atTarget());
  TEST_ASSERT_FLOAT_WITHIN(3.0, 45.0, p.pos - start);
}

// No angle sensor at all: the wheels at their nominal ratio, positions relative.
Platform withoutSensor() {
  Platform p(Tuning::defaults(), /*learnedWheels=*/false);
  p.pos = 123.0;  // relative 0 is not the sensor's 0
  p.sensorWorks = false;
  p.runMs(200);  // the first reading goes stale before the odometry sees it
  p.useOdometry = true;
  p.step();
  return p;
}

void test_sim_runs_on_the_wheels_without_a_sensor() {
  Platform p = withoutSensor();
  TEST_ASSERT_TRUE(p.odo.wheelsReason() == Odometry::WheelsReason::NoSensor);
  TEST_ASSERT_TRUE(p.m.setSpeed(20.0f, p.now));
  p.runMsWithClient(8000);
  TEST_ASSERT_EQUAL(Motion::Fault::None, p.m.fault());
  TEST_ASSERT_FLOAT_WITHIN(1.5, 20.0, p.vel);  // within the nominal ratio's error
  p.m.stop();
  p.runMs(4000);
  const double start = p.pos;
  TEST_ASSERT_TRUE(p.m.moveBy(90.0f));
  p.runMs(15000);
  TEST_ASSERT_TRUE(p.m.atTarget());
  TEST_ASSERT_FLOAT_WITHIN(3.0, 90.0, p.pos - start);
}

void test_sim_target_stays_put_when_the_sensor_turns_up() {
  Platform p = withoutSensor();
  TEST_ASSERT_TRUE(p.m.moveBy(60.0f));
  p.runMs(12000);
  TEST_ASSERT_TRUE(p.m.atTarget());
  const double held = p.pos;
  p.sensorWorks = true;  // e.g. a loose connector
  p.runMs(3000);
  TEST_ASSERT_TRUE(p.odo.absolute());
  TEST_ASSERT_EQUAL(Motion::Fault::None, p.m.fault());
  TEST_ASSERT_TRUE(p.m.atTarget());
  TEST_ASSERT_FLOAT_WITHIN(1.5, held, p.pos);
}

void test_sim_blocked_platform_cuts_the_motors() {
  Platform p;
  p.useOdometry = true;
  p.m.setSpeed(20.0f, p.now);
  p.runMsWithClient(6000);
  p.stuck = true;  // something jams the platform; the speed loop pushes harder
  p.runMsWithClient(4000);
  TEST_ASSERT_EQUAL(Motion::Fault::Blocked, p.m.fault());
  TEST_ASSERT_EQUAL_INT16(0, p.lastTorque);
  TEST_ASSERT_EQUAL(0, p.odo.sensorSlips());  // not mistaken for the belt
}

void test_sim_board_link_loss_resumes_gently() {
  Platform p;
  p.m.setSpeed(20.0f, p.now);
  p.runMsWithClient(8000);
  p.boardsConnected = false;  // cable off for 3 s: the platform coasts down
  p.runMsWithClient(3000);
  TEST_ASSERT_TRUE(p.vel < 10.0);
  p.boardsConnected = true;
  p.resetStats();
  p.runMsWithClient(500);
  // Ramps up from where it is instead of slamming to torque_max.
  TEST_ASSERT_TRUE(p.maxTorque < Tuning::defaults().torqueMax);
  p.runMsWithClient(8000);
  TEST_ASSERT_FLOAT_WITHIN(1.0, 20.0, p.vel);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_idle_sends_nothing);
  RUN_TEST(test_speed_mode_pushes_towards_the_target);
  RUN_TEST(test_speed_is_capped_at_max_speed);
  RUN_TEST(test_non_finite_commands_are_refused);
  RUN_TEST(test_manual_watchdog_stops_speed_mode);
  RUN_TEST(test_manual_watchdog_is_fed_by_pings);
  RUN_TEST(test_manual_watchdog_releases_torque_mode);
  RUN_TEST(test_sensor_loss_trips_closed_loop);
  RUN_TEST(test_torque_mode_needs_no_sensor);
  RUN_TEST(test_overspeed_trips);
  RUN_TEST(test_blocked_platform_trips);
  RUN_TEST(test_acceleration_feedforward_follows_the_ramp);
  RUN_TEST(test_speeding_up_against_the_torque_trips);
  RUN_TEST(test_braking_against_the_torque_does_not_trip);
  RUN_TEST(test_speeding_up_again_after_slowing_down_trips);
  RUN_TEST(test_overshoot_of_the_speed_loop_does_not_trip);
  RUN_TEST(test_next_command_clears_a_fault);
  RUN_TEST(test_stop_without_sensor_releases_at_once);
  RUN_TEST(test_stop_brakes_then_releases);
  RUN_TEST(test_goto_directions);
  RUN_TEST(test_goto_needs_the_sensor);
  RUN_TEST(test_relative_moves_add_up);
  RUN_TEST(test_angle_hold_releases_and_reengages);
  RUN_TEST(test_zero_shift_moves_the_target);
  RUN_TEST(test_program_phases_and_cycles);
  RUN_TEST(test_program_remaining_time);
  RUN_TEST(test_autostart_program_runs_without_boards_at_boot);
  RUN_TEST(test_no_board_pauses_without_wind_up);
  RUN_TEST(test_sim_speed_mode_reaches_and_holds_speed);
  RUN_TEST(test_sim_angle_move_arrives_and_lets_go);
  RUN_TEST(test_sim_stop_brakes_to_standstill);
  RUN_TEST(test_sim_wrong_sensor_direction_trips);
  RUN_TEST(test_sim_speed_holds_on_the_wheels_when_the_sensor_fails);
  RUN_TEST(test_sim_blocked_platform_cuts_the_motors);
  RUN_TEST(test_sim_runs_on_the_wheels_without_a_sensor);
  RUN_TEST(test_sim_target_stays_put_when_the_sensor_turns_up);
  RUN_TEST(test_sim_board_link_loss_resumes_gently);
  return UNITY_END();
}
