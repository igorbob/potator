#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

#include "hoverboard_protocol.h"

// One hoverboard mainboard running hoverboard-firmware/ (VARIANT_USART, TANK_STEERING,
// torque mode), connected over UART. Wire format: hoverboard_protocol.h.
//
// The baud rate is detected: the rates in config::HOVER_BAUDS are tried in turn until valid
// feedback frames arrive.
class Hoverboard {
 public:
  using Feedback = hoverboard_protocol::FeedbackFrame;

  Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name);

  void begin(uint32_t now);

  // Drain the UART, parse feedback frames, and step the baud-rate search. Call every loop.
  void poll(uint32_t now);

  // Send a torque command. The second wheel gets the mirrored value, so both wheels of a
  // board push the platform the same way round.
  void sendTorque(int16_t torque);

  bool connected(uint32_t now) const;
  // Last valid feedback; all zero until the first frame arrives.
  const Feedback& feedback() const { return parser_.frame(); }
  uint32_t baud() const { return baud_; }
  uint32_t goodFrames() const { return goodFrames_; }
  uint32_t badFrames() const { return parser_.badFrames(); }
  const char* name() const { return name_; }

 private:
  void setBaudIndex(size_t index, uint32_t now);

  HardwareSerial& port_;
  const int rxPin_;
  const int txPin_;
  const char* name_;

  hoverboard_protocol::FeedbackParser parser_;
  uint32_t lastFeedbackMs_ = 0;
  bool everReceived_ = false;
  uint32_t goodFrames_ = 0;

  size_t baudIndex_ = 0;
  uint32_t baud_ = 0;
  uint32_t baudSetMs_ = 0;
};
