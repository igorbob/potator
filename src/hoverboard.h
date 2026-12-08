#pragma once

#include <Arduino.h>
#include <HardwareSerial.h>

// One hoverboard mainboard connected over UART.
//
// Wire protocol (little endian, packed), unchanged from the previous firmware:
//   command  -> start(0xABCD) motor1 motor2 checksum
//   feedback <- start(0xABCD) cmd1 cmd2 speedR speedL batVoltage boardTemp cmdLed checksum
// checksum = XOR of all preceding 16-bit fields.
class Hoverboard {
 public:
  struct Feedback {
    int16_t cmd1;
    int16_t cmd2;
    int16_t speedR;
    int16_t speedL;
    int16_t batVoltage;  // volts * 100
    int16_t boardTemp;   // degC * 10
    uint16_t cmdLed;
  };

  Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name);

  void begin(uint32_t baud);

  // Drain the UART and parse any complete feedback frames. Call every loop.
  void poll();

  // Send a speed command. Motor 2 is mirrored so both wheels turn the platform the same way.
  void sendSpeed(int16_t speed);

  bool connected(uint32_t now) const;
  const Feedback& feedback() const { return feedback_; }
  uint32_t lastFeedbackMs() const { return lastFeedbackMs_; }
  uint32_t badFrames() const { return badFrames_; }
  const char* name() const { return name_; }

 private:
  static constexpr uint16_t START_FRAME = 0xABCD;

  struct __attribute__((packed)) CommandFrame {
    uint16_t start;
    int16_t motor1;
    int16_t motor2;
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

  void handleFrame();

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
  uint32_t badFrames_ = 0;
};
