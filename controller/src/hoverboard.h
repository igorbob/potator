#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

// One hoverboard mainboard running hoverboard-firmware/ (VARIANT_USART, TANK_STEERING,
// torque mode), connected over UART.
//
// Wire protocol (little endian, packed):
//   command  -> start(0xABCD) cmd1 cmd2 checksum
//   feedback <- start(0xABCD) cmd1 cmd2 speedR speedL batVoltage boardTemp cmdLed checksum
// checksum = XOR of all preceding 16-bit fields. With TANK_STEERING, cmd1 drives the left
// wheel and cmd2 the right wheel. The board sends feedback every 10 ms on its own.
//
// The baud rate is detected: the rates in config::HOVER_BAUDS are tried in turn until valid
// feedback frames arrive.
class Hoverboard {
 public:
  struct Feedback {
    int16_t cmd1;
    int16_t cmd2;
    int16_t speedR;      // wheel rpm
    int16_t speedL;      // wheel rpm
    int16_t batVoltage;  // volts * 100
    int16_t boardTemp;   // degC * 10
    uint16_t cmdLed;
  };

  Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name);

  void begin(uint32_t now);

  // Drain the UART, parse feedback frames, and step the baud-rate search. Call every loop.
  void poll(uint32_t now);

  // Send a torque command. The second wheel gets the mirrored value, so both wheels of a
  // board push the platform the same way round.
  void sendTorque(int16_t torque);

  bool connected(uint32_t now) const;
  const Feedback& feedback() const { return feedback_; }
  uint32_t baud() const { return baud_; }
  uint32_t goodFrames() const { return goodFrames_; }
  uint32_t badFrames() const { return badFrames_; }
  const char* name() const { return name_; }

 private:
  static constexpr uint16_t START_FRAME = 0xABCD;

  struct __attribute__((packed)) CommandFrame {
    uint16_t start;
    int16_t cmd1;
    int16_t cmd2;
    uint16_t checksum;
  };

  struct __attribute__((packed)) FeedbackFrame {
    uint16_t start;
    int16_t cmd1;
    int16_t cmd2;
    int16_t speedR;
    int16_t speedL;
    int16_t batVoltage;
    int16_t boardTemp;
    uint16_t cmdLed;
    uint16_t checksum;
  };

  void handleFrame(uint32_t now);
  void setBaudIndex(size_t index, uint32_t now);

  HardwareSerial& port_;
  const int rxPin_;
  const int txPin_;
  const char* name_;

  FeedbackFrame rx_{};
  size_t rxIdx_ = 0;
  uint8_t prevByte_ = 0;

  Feedback feedback_{};
  uint32_t lastFeedbackMs_ = 0;
  bool everReceived_ = false;
  uint32_t goodFrames_ = 0;
  uint32_t badFrames_ = 0;

  size_t baudIndex_ = 0;
  uint32_t baud_ = 0;
  uint32_t baudSetMs_ = 0;
};
