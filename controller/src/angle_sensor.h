#pragma once

#include <AS5600.h>
#include <Arduino.h>
#include <Wire.h>

#include "position_tracker.h"

// AS5600 magnetic angle sensor on I2C, turned into a multi-turn platform position and a speed
// (see PositionTracker for how).
//
// Failure handling: a stuck bus costs at most 5 ms per read (I2C timeout); after
// SENSOR_BUS_RESET_ERRORS failed reads in a row the I2C driver is restarted; a sensor missing at
// boot is looked for again every second.
class AngleSensor {
 public:
  enum class Magnet : uint8_t { Unknown, Ok, Missing, TooWeak, TooStrong };

  explicit AngleSensor(TwoWire& wire);

  bool begin(int sda, int scl, uint32_t hz);

  // Read the sensor and advance the speed observer by dt seconds. Call at the control rate.
  void update(uint32_t nowMs, float dt);

  void setBandwidth(float hz) { tracker_.setBandwidth(hz); }

  // True while readings are fresh and a magnet is detected. A magnet reported as too weak or
  // too strong still gives readings; that is only shown as a warning.
  bool ok() const { return ok_; }
  // Platform position in degrees, continuous (not wrapped), before any zero offset.
  double position() const { return tracker_.position(); }
  // Platform speed in deg/s.
  float velocity() const { return tracker_.velocity(); }

  uint16_t raw() const { return tracker_.lastRaw(); }
  Magnet magnet() const { return magnet_; }
  uint32_t readErrors() const { return readErrors_; }
  uint32_t glitches() const { return tracker_.glitches(); }
  uint32_t busResets() const { return busResets_; }

  static const char* magnetName(Magnet m);

 private:
  void startBus();
  void readStatus(uint32_t nowMs);
  bool readRaw(uint16_t& raw);
  void countError(uint32_t nowMs);

  TwoWire& wire_;
  AS5600 as5600_;
  PositionTracker tracker_;
  int sda_ = -1;
  int scl_ = -1;
  uint32_t hz_ = 0;

  bool present_ = false;
  bool ok_ = false;
  Magnet magnet_ = Magnet::Unknown;
  uint32_t lastStatusMs_ = 0;  // also paces the search for a missing sensor

  uint32_t readErrors_ = 0;
  uint16_t errorRun_ = 0;  // failed reads in a row
  uint32_t lastBusResetMs_ = 0;
  uint32_t busResets_ = 0;
};
