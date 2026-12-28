#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

#include "hoverboard_protocol.h"

// One hoverboard mainboard running hoverboard-firmware/ (VARIANT_USART, TANK_STEERING,
// torque mode), connected over UART. Wire format: hoverboard_protocol.h.
//
// The baud rate is detected: the rates in config::HOVER_BAUDS are tried in turn until valid
// feedback frames arrive.
//
// With the extended feedback frame, the hall-edge counters of both wheels are unwrapped into
// continuous counts (wheelCount). They restart at 0 when the link comes back after a loss.
class Hoverboard {
 public:
  using Feedback = hoverboard_protocol::Feedback;
  enum Side : uint8_t { Left = 0, Right = 1 };

  Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name);

  void begin(uint32_t now);

  // Drain the UART, parse feedback frames, and step the baud-rate search. Call every loop.
  void poll(uint32_t now);

  // Send a torque command. The second wheel gets the mirrored value, so both wheels of a
  // board push the platform the same way round.
  void sendTorque(int16_t torque);

  bool connected(uint32_t now) const;
  // Last valid feedback; all zero until the first frame arrives.
  const Feedback& feedback() const { return parser_.feedback(); }
  uint32_t baud() const { return baud_; }
  uint32_t goodFrames() const { return goodFrames_; }
  uint32_t badFrames() const { return parser_.badFrames(); }
  // Times the UART receive buffer had to be cleared because it could not be read.
  uint32_t rxResets() const { return rxResets_; }
  const char* name() const { return name_; }

  // Hall counts are available: connected, and the board sends extended frames.
  bool wheelCountsValid(uint32_t now) const { return countsValid_ && connected(now); }
  int32_t wheelCount(Side s) const { return counts_[s]; }
  // How long ago the board sampled the counts in the last frame, in microseconds (the time
  // since it arrived plus the time it took to send).
  uint32_t feedbackAgeUs(uint32_t nowUs) const;

 private:
  void setBaudIndex(size_t index, uint32_t now);
  void takeCounts(const Feedback& fb);

  HardwareSerial& port_;
  const int rxPin_;
  const int txPin_;
  const char* name_;

  hoverboard_protocol::FeedbackParser parser_;
  uint32_t lastFeedbackMs_ = 0;
  uint32_t lastFeedbackUs_ = 0;
  bool everReceived_ = false;
  uint32_t goodFrames_ = 0;
  uint32_t rxResets_ = 0;

  bool countsValid_ = false;
  uint16_t lastHall_[2] = {0, 0};
  int32_t counts_[2] = {0, 0};

  size_t baudIndex_ = 0;
  uint32_t baud_ = 0;
  uint32_t baudSetMs_ = 0;
};
