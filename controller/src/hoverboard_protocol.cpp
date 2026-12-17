#include "hoverboard_protocol.h"

namespace hoverboard_protocol {

CommandFrame makeCommand(int16_t cmd1, int16_t cmd2) {
  CommandFrame f;
  f.start = START_FRAME;
  f.cmd1 = cmd1;
  f.cmd2 = cmd2;
  f.checksum = f.start ^ static_cast<uint16_t>(cmd1) ^ static_cast<uint16_t>(cmd2);
  return f;
}

uint16_t checksumOf(const FeedbackFrame& f) {
  return f.start ^ static_cast<uint16_t>(f.cmd1) ^ static_cast<uint16_t>(f.cmd2) ^
         static_cast<uint16_t>(f.speedR) ^ static_cast<uint16_t>(f.speedL) ^
         static_cast<uint16_t>(f.batVoltage) ^ static_cast<uint16_t>(f.boardTemp) ^ f.cmdLed;
}

void FeedbackParser::reset() {
  rxIdx_ = 0;
  prevByte_ = 0;
}

bool FeedbackParser::push(uint8_t b) {
  auto* buf = reinterpret_cast<uint8_t*>(&rx_);
  const uint16_t lastTwo = (static_cast<uint16_t>(b) << 8) | prevByte_;
  prevByte_ = b;

  if (lastTwo == START_FRAME) {
    // Start of a new frame (resync even if we were mid-frame).
    rx_.start = START_FRAME;
    rxIdx_ = 2;
    return false;
  }
  if (rxIdx_ < 2) return false;  // waiting for a start word

  buf[rxIdx_++] = b;
  if (rxIdx_ < sizeof(FeedbackFrame)) return false;

  rxIdx_ = 0;
  if (checksumOf(rx_) != rx_.checksum) {
    badFrames_++;
    return false;
  }
  frame_ = rx_;
  return true;
}

}  // namespace hoverboard_protocol
