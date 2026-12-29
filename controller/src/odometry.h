#pragma once

#include <stddef.h>
#include <stdint.h>

#include "tracking_observer.h"

// Combines the angle sensor with the hall counts of the four hoverboard wheels. Pure logic:
// main feeds it every control step, the unit tests feed it a simulated platform.
//
// The sensor stays the reference: it is absolute and 10x finer than a hall count (~1.2 deg).
// The wheels are a second, independent opinion. Each wheel, and the sensor, can slip on its
// own, so they vote over the last ODO_TRAVEL_WINDOW_DEG of travel:
//
//   one wheel disagrees               that wheel slipped: counted, then ignored
//   the sensor disagrees with most    the magnet belt slipped: the zero offset is corrected
//   wheels                            by the difference (takeOffsetCorrection), motion goes on
//   the sensor keeps slipping         run on the wheels instead (source Wheels), heading
//                                     marked uncertain; back to the sensor once it agrees again
//   wheels turn, sensor stands still  blocked() (over ODO_BLOCKED_WINDOW_DEG of wheel travel):
//                                     the platform is stuck, or the belt slips completely.
//                                     Motion cuts the motors
//   sensor fails                      run on the wheels; back to the sensor when it returns
//   no sensor since power-on          run on the wheels, positions relative (absolute() false):
//                                     where setRelativePosition put them. Absolute as soon as
//                                     the sensor gives a position (takeFrameShift)
//
// Wheel ratios (platform degrees per hall count, signed) are learned while the sensor is
// trusted, per wheel, and can be stored (setRatios). A wheel counts as learned after
// ODO_CALIBRATED_DEG of travel. Until then it is only used when there is nothing better (no
// trusted sensor, fewer than ODO_MIN_WHEELS learned wheels), at the nominal ratio from the
// geometry in config.h, signed by WHEEL_COUNT_SIGN.
//
// Limits: wheels only check the sensor over a limited travel, so a belt that creeps slowly
// (less than ~ODO_SLIP_DEG per ODO_TRAVEL_WINDOW_DEG) goes unnoticed; for a while after a slip
// the threshold is ODO_CREEP_DEG instead. All wheels slipping alike (e.g. braking too hard)
// looks like the belt slipping. Two wheels alone (one board, no sensor) can't tell which of
// them slipped.
class Odometry {
 public:
  static constexpr size_t NUM_WHEELS = 4;  // hoverboard 1 left, right; hoverboard 2 left, right

  enum class Source : uint8_t { None, Sensor, Wheels };
  enum class WheelsReason : uint8_t { None, SensorLost, SensorSlipping, NoSensor };

  struct WheelInput {
    bool valid = false;  // board connected, extended feedback, recent
    int32_t count = 0;   // hall edges, continuous while valid
    float ageS = 0.0f;   // how old the count is
    // The board times its hall edges (HallTiming): frac is where the wheel is now between
    // count and count + 1 (about). Without, the count is moved on by the speed over ageS.
    bool timed = false;
    float frac = 0.0f;
  };

  struct Input {
    uint32_t nowMs = 0;
    float dt = 0.0f;
    bool sensorOk = false;
    double sensorPos = 0.0;  // deg, continuous, before any zero offset
    float sensorVel = 0.0f;  // deg/s
    WheelInput wheels[NUM_WHEELS];
  };

  struct WheelInfo {
    bool active;        // calibrated and counting: used
    bool calibrated;
    bool nominal;       // used at the nominal ratio (not learned yet)
    float ratio;        // learned platform deg per hall count (0 = not known yet)
    float learnedDeg;   // travel the ratio was learned over
    float deviation;    // deg, recent disagreement with the reference
    uint32_t slips;
  };

  // First guess for the ratio, from the geometry in config.h (unsigned).
  static float nominalRatio();

  // Bandwidth of the wheel speed estimate; capped at ODO_MAX_BANDWIDTH_HZ, or at
  // ODO_MAX_BANDWIDTH_TIMED_HZ while all the wheels in use are timed.
  void setBandwidth(float hz);
  // Stored ratios (0 = not known). Implausible values are ignored.
  void setRatios(const float ratios[NUM_WHEELS]);
  void resetCalibration();

  void update(const Input& in);

  Source source() const { return source_; }
  WheelsReason wheelsReason() const { return source_ == Source::Wheels ? reason_ : WheelsReason::None; }
  bool ok() const { return source_ != Source::None; }
  // deg, continuous, in the sensor's frame (subtract the zero offset as for the sensor).
  double position() const { return position_; }
  // The sensor has given a position since power-on. Until then positions are relative.
  bool absolute() const { return havePosition_; }
  // While positions are relative: makes the present position pos. Refused (false) once they
  // are absolute.
  bool setRelativePosition(double pos);
  // Degrees the position jumped since the last call when it became absolute: what was
  // relative to the old position (a target) moves by as much.
  double takeFrameShift();
  float velocity() const { return velocity_; }
  // True in the step where a blocked platform was detected (Motion then trips).
  bool blocked() const { return blocked_; }

  // Degrees to add to the zero offset since the last call: belt slips, and the difference
  // found when going back from the wheels to the sensor.
  double takeOffsetCorrection();

  // The absolute heading rests on wheel odometry over a long way (or a belt that slipped
  // repeatedly) and may be off by a few degrees. Cleared when the zero is set.
  bool headingUncertain() const { return headingUncertain_; }
  void clearHeadingUncertain() { headingUncertain_ = false; }

  uint32_t sensorSlips() const { return sensorSlips_; }
  double lastCorrection() const { return lastCorrection_; }
  // How far the wheels were off (within a turn) when the sensor last took over from them.
  double returnGap() const { return returnGap_; }
  uint32_t blockedEvents() const { return blockedEvents_; }
  size_t activeWheels() const { return activeCount_; }
  // All the wheels in use are timed (and there is at least one).
  bool timed() const { return timed_; }
  float wheelVelocity() const { return observer_.velocity(); }
  WheelInfo wheel(size_t i) const;

  static const char* sourceName(Source s);
  static const char* reasonName(WheelsReason r);

 private:
  struct Wheel {
    // Counting.
    bool havePrev = false;  // the count is continuous since the last step
    bool fresh = false;     // first step of a continuous run: no increment yet
    int32_t prevCount = 0;
    double pos = 0.0;       // sum of ratio * count increments, deg
    double now = 0.0;       // pos extrapolated to the present (counts arrive late)
    double dNow = 0.0;      // change of now in this step
    bool active = false;
    bool wasActive = false;

    // Learning.
    float ratio = 0.0f;
    bool calibrated = false;
    double sxy = 0.0;  // least squares (sensor travel vs counts) with fading memory
    double sxx = 0.0;
    float learnedDeg = 0.0f;
    uint8_t rejects = 0;
    bool winOk = false;
    int32_t winStart = 0;

    // Comparing.
    double resid = 0.0;   // vs the sensor, over recent travel
    double anchor = 0.0;  // now - anchor is this wheel's opinion of the consensus position
    double aPrev = 0.0;
    float deviation = 0.0f;
    uint32_t slips = 0;
  };

  bool joining(const Wheel& w) const { return w.active && (!w.wasActive || w.fresh); }
  double usedRatio(size_t i) const;
  void returnToSensor(const Input& in);
  void countWheels(const Input& in);
  void learn(const Input& in, bool ok, double dS);
  void startWindow();
  void learnWheel(Wheel& w, double dS, int32_t dc);
  static void forget(Wheel& w);
  void updateConsensus(float dt, bool checkOutliers);
  void compareWithSensor(const Input& in, double dS);
  void wheelSlipped(Wheel& w);
  void correct(double e);
  void registerSlip(uint32_t now);
  bool slipStorm(uint32_t now) const;
  void selectSource(const Input& in, double dS, bool sensorStep);
  void enterWheels(const Input& in, WheelsReason reason);
  void enterSensor(double correction);

  Wheel wheels_[NUM_WHEELS];
  size_t activeCount_ = 0;
  bool timed_ = false;
  float bandwidthHz_ = 0.0f;   // asked for
  float observerHz_ = -1.0f;   // in use
  bool nominal_ = false;      // wheels without a learned ratio are used, at the nominal one
  bool usedNominal_ = false;  // ... and were, since running on the wheels

  Source source_ = Source::None;
  WheelsReason reason_ = WheelsReason::None;
  bool havePosition_ = false;  // the sensor gave a position at least once
  double position_ = 0.0;
  float velocity_ = 0.0f;

  bool prevSensorOk_ = false;
  double prevSensorPos_ = 0.0;

  // Learning window.
  bool winActive_ = false;
  double winTravel_ = 0.0;
  bool eventInWindow_ = false;

  // Wheel consensus: median of the wheels, in the same frame as position_.
  bool consensusValid_ = false;
  double pw_ = 0.0;
  double dPw_ = 0.0;
  TrackingObserver observer_;
  double h_ = 0.0;  // position_ = pw_ + h_ while running on the wheels
  double wheelsEnteredPw_ = 0.0;

  // Sensor checks while running on the wheels.
  bool trusting_ = false;
  double trustResid_ = 0.0;
  uint32_t trustSinceMs_ = 0;
  double trustTravel_ = 0.0;

  // Sensor slips.
  uint32_t slipTimes_[8] = {};  // when the last sensor slips happened (ring)
  uint8_t slipCount_ = 0;        // entries in slipTimes_ since the sensor was last trusted anew
  uint8_t slipIdx_ = 0;
  uint32_t sensorSlips_ = 0;
  double lastCorrection_ = 0.0;
  double tailTravel_ = 0.0;  // travel left in which a smaller disagreement still counts
  double creepSum_ = 0.0;    // corrections for creep since the last counted slip
  double offsetCorrection_ = 0.0;
  double frameShift_ = 0.0;
  double returnGap_ = 0.0;
  bool headingUncertain_ = false;

  // Blocked platform: wheel and sensor travel over the last ODO_BLOCKED_WINDOW_DEG.
  double recentWheels_ = 0.0;
  double recentSensor_ = 0.0;
  bool blocked_ = false;
  uint32_t blockedEvents_ = 0;
};
