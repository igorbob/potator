#pragma once

#include <AS5600.h>
#include <Arduino.h>
#include <Wire.h>

// AS5600 magnetic angle sensor, turned into a multi-turn platform position and a speed.
//
// The raw 12-bit angle is unwrapped into a continuous position, so the platform can turn any
// number of times. Speed comes from a second-order tracking observer on that position: it
// is smooth and has sub-tick resolution, which a plain difference between samples does not
// have at low speeds. Its bandwidth (Tuning::velBandwidthHz) trades lag for noise.
class AngleSensor {
 public:
  enum class Magnet : uint8_t { Unknown, Ok, Missing, TooWeak, TooStrong };

  explicit AngleSensor(TwoWire& wire) : wire_(wire), as5600_(&wire) {}

  bool begin(int sda, int scl, uint32_t hz);

  // Read the sensor and advance the observer by dt seconds. Call at the control rate.
  void update(uint32_t nowMs, float dt);

  void setBandwidth(float hz);

  // True while readings are fresh and a magnet is detected. A magnet reported as too weak or
  // too strong still gives readings; that is only shown as a warning.
  bool ok() const { return ok_; }
  // Platform position in degrees, continuous (not wrapped), before any zero offset.
  double position() const { return position_; }
  // Platform speed in deg/s.
  float velocity() const { return velEst_; }

  uint16_t raw() const { return lastRaw_; }
  Magnet magnet() const { return magnet_; }
  uint32_t readErrors() const { return readErrors_; }
  uint32_t glitches() const { return glitches_; }

  static const char* magnetName(Magnet m);

 private:
  void readStatus(uint32_t nowMs);
  bool readRaw(uint16_t& raw);

  TwoWire& wire_;
  AS5600 as5600_;
  bool present_ = false;
  bool ok_ = false;
  bool haveReading_ = false;

  uint16_t lastRaw_ = 0;
  int64_t ticks_ = 0;      // unwrapped raw count
  double position_ = 0.0;  // deg
  uint8_t glitchRun_ = 0;
  uint32_t lastGoodMs_ = 0;
  uint32_t lastStatusMs_ = 0;
  Magnet magnet_ = Magnet::Unknown;

  // Observer state.
  double posEst_ = 0.0;
  float velEst_ = 0.0f;
  float kpObs_ = 0.0f;
  float kiObs_ = 0.0f;

  uint32_t readErrors_ = 0;
  uint32_t glitches_ = 0;
};
