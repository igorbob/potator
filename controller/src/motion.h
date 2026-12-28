#pragma once

#include <stdint.h>

#include "control.h"
#include "settings.h"

// Decides the torque to send to the hoverboards. Pure logic: no I/O, time and the sensor
// reading are passed in, so it is unit tested off-target (test/test_motion).
//
// Modes:
//   idle      no torque, the platform can be turned by hand
//   stopping  brake to standstill at brake_decel, then idle
//   speed     hold a speed (deg/s); changes ramp at accel
//   angle     go to an angle with an accel/cruise/brake profile, then hold it: the motors
//             are released once there and re-engage when pushed off by more than 2x the
//             tolerance
//   torque    open loop: a fixed torque, no sensor needed. For checking direction and
//             friction while commissioning
//   program   wait delay -> spin at speed for duration -> repeat cycles times
//
// Safety:
// - Speed and torque mode stop when no web client is heard from for MANUAL_WATCHDOG_MS.
// - A sensor fault, overspeed, the platform speeding up against the applied torque, or a
//   blocked platform (wheels turning, platform not) cuts the torque and goes to idle, with the
//   reason in fault(). The next motion command clears it.
// - With no hoverboard connected, every mode pauses (zero torque, see paused()); it carries
//   on from the measured speed when a board comes back.
// - Commands with a non-finite value (NaN, inf) are refused.
class Motion {
 public:
  enum class Mode : uint8_t { Idle, Stopping, Speed, Angle, Torque, Program };
  enum class Phase : uint8_t { Waiting, Spinning, Done };
  enum class Fault : uint8_t { None, Sensor, Overspeed, Direction, Blocked };
  enum class Direction : uint8_t { Shortest, Positive, Negative };

  struct Input {
    uint32_t nowMs;
    float dt;              // seconds since the previous update
    double position;       // deg, continuous, zero offset applied
    float velocity;        // deg/s
    bool sensorOk;         // position and velocity are valid (angle sensor or wheel odometry)
    bool boardConnected;   // at least one hoverboard is connected
    bool blocked;          // the wheels turn but the platform doesn't (Odometry::blocked)
  };

  void begin(const Tuning& tuning, const Program& program, uint32_t now);

  void setTuning(const Tuning& t) { tuning_ = t; }
  void setProgram(const Program& p) { program_ = p; }
  const Tuning& tuning() const { return tuning_; }
  const Program& program() const { return program_; }

  // ---- commands (main loop only). Those returning bool return false when refused.
  void stop();     // brake to standstill, then idle
  void release();  // cut the torque now; the platform coasts
  bool setSpeed(float dps, uint32_t now);
  bool setTorque(float torque, uint32_t now);
  bool goToAngle(float angle, Direction dir);  // angle in [0, 360); needs the sensor
  bool moveBy(float degrees);                  // relative to the current target or position
  void startProgram(uint32_t now);             // from the start: wait, then spin
  void startSpinNow(uint32_t now);             // program, skipping the wait
  void feedWatchdog(uint32_t now) { lastContactMs_ = now; }
  // The zero offset changed by delta: every position is now delta lower.
  void shiftPosition(double delta);

  // Advance one control step; returns the torque for the hoverboards.
  int16_t update(const Input& in);

  // ---- state for the web UI
  Mode mode() const { return mode_; }
  Phase phase() const { return phase_; }
  Fault fault() const { return fault_; }
  int16_t torque() const { return torque_; }
  float speedRef() const { return speedRef_; }      // current (ramped) speed setpoint
  float speedTarget() const { return speedTarget_; }
  float manualSpeed() const { return manualSpeed_; }
  float manualTorque() const { return manualTorque_; }
  double targetPosition() const { return targetPos_; }
  bool atTarget() const { return atTarget_; }
  bool released() const { return released_; }
  bool paused() const { return paused_; }           // waiting for a hoverboard
  uint16_t completedCycles() const { return completedCycles_; }
  uint32_t phaseRemainingMs(uint32_t now) const;
  const SpeedLoop& speedLoop() const { return speedLoop_; }

  static const char* modeName(Mode m);
  static const char* phaseName(Phase p);
  static const char* faultName(Fault f);

 private:
  void enterMode(Mode m);
  void enterPhase(Phase p, uint32_t now);
  void trip(Fault f);
  void startMove(double target);
  void checkRunaway(const Input& in);
  void advanceProgram(uint32_t now);
  int16_t runSpeed(const Input& in, float target, float accel, float decel);
  int16_t runAngle(const Input& in);

  Tuning tuning_ = Tuning::defaults();
  Program program_ = Program::defaults();
  SpeedLoop speedLoop_;

  Mode mode_ = Mode::Idle;
  Fault fault_ = Fault::None;
  bool paused_ = false;

  float manualSpeed_ = 0.0f;
  float manualTorque_ = 0.0f;
  uint32_t lastContactMs_ = 0;

  float speedTarget_ = 0.0f;
  float speedRef_ = 0.0f;
  int16_t torque_ = 0;

  // Released at standstill (speed/program/stopping) or at target (angle).
  bool released_ = false;
  bool settling_ = false;  // setpoint 0 and slower than STOPPED_DPS since settlingSinceMs_
  uint32_t settlingSinceMs_ = 0;

  double targetPos_ = 0.0;
  bool atTarget_ = false;

  Phase phase_ = Phase::Waiting;
  uint32_t phaseStartMs_ = 0;
  uint16_t completedCycles_ = 0;

  // Runaway check: since when the platform moves against the torque, and its lowest speed since.
  bool opposing_ = false;
  uint32_t opposingSinceMs_ = 0;
  float opposingMinSpeed_ = 0.0f;

  // Latest inputs, for commands that need the current position.
  double position_ = 0.0;
  bool sensorOk_ = false;
};
