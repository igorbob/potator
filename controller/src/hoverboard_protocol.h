#pragma once

#include <stddef.h>
#include <stdint.h>

// Serial protocol of hoverboard-firmware/ (VARIANT_USART). Pure logic, no I/O.
//
// Frames are little endian and packed:
//   command  -> start(0xABCD) cmd1 cmd2 checksum
//   feedback <- start(0xABCD) cmd1 cmd2 speedR speedL batVoltage boardTemp cmdLed checksum
// checksum = XOR of all preceding 16-bit fields. With TANK_STEERING, cmd1 drives the left
// wheel and cmd2 the right wheel. The board sends feedback every 10 ms on its own.
namespace hoverboard_protocol {

constexpr uint16_t START_FRAME = 0xABCD;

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
  int16_t speedR;      // wheel rpm
  int16_t speedL;      // wheel rpm
  int16_t batVoltage;  // volts * 100
  int16_t boardTemp;   // degC * 10
  uint16_t cmdLed;
  uint16_t checksum;
};

CommandFrame makeCommand(int16_t cmd1, int16_t cmd2);
uint16_t checksumOf(const FeedbackFrame& f);

// Byte-wise feedback frame receiver. Resynchronises on every start word, so a lost or
// corrupted byte costs at most one frame.
class FeedbackParser {
 public:
  // Feed one received byte. Returns true when it completes a frame with a valid checksum,
  // which is then available from frame().
  bool push(uint8_t b);
  // Drop a partly received frame (e.g. after a baud rate change).
  void reset();

  const FeedbackFrame& frame() const { return frame_; }
  uint32_t badFrames() const { return badFrames_; }

 private:
  FeedbackFrame rx_{};
  FeedbackFrame frame_{};
  size_t rxIdx_ = 0;  // bytes of rx_ filled; 0 = waiting for a start word
  uint8_t prevByte_ = 0;
  uint32_t badFrames_ = 0;
};

}  // namespace hoverboard_protocol
