#include "hoverboard_protocol.h"

namespace hoverboard_protocol {

static_assert(sizeof(FeedbackFrameExt) >= sizeof(FeedbackFrame) &&
                  sizeof(FeedbackFrameExt) >= sizeof(FeedbackFrameExtV1),
              "rx_ holds the largest frame");

CommandFrame makeCommand(int16_t cmd1, int16_t cmd2) {
  CommandFrame f;
  f.start = START_FRAME;
  f.cmd1 = cmd1;
  f.cmd2 = cmd2;
  f.checksum = checksumOf(f);
  return f;
}

uint16_t xorWords(const void* frame, size_t words) {
  const auto* b = static_cast<const uint8_t*>(frame);
  uint16_t sum = 0;
  for (size_t i = 0; i < words; i++) {
    sum ^= static_cast<uint16_t>(b[2 * i] | (b[2 * i + 1] << 8));
  }
  return sum;
}

void FeedbackParser::reset() {
  rxIdx_ = 0;
  prevByte_ = 0;
}

bool FeedbackParser::push(uint8_t b) {
  const uint16_t lastTwo = (static_cast<uint16_t>(b) << 8) | prevByte_;
  prevByte_ = b;

  if (lastTwo == START_FRAME || lastTwo == START_FRAME_EXT_V1 || lastTwo == START_FRAME_EXT) {
    // Start of a new frame (resync even if we were mid-frame).
    rx_.bytes[0] = static_cast<uint8_t>(lastTwo);
    rx_.bytes[1] = static_cast<uint8_t>(lastTwo >> 8);
    rxSize_ = lastTwo == START_FRAME          ? sizeof(FeedbackFrame)
              : lastTwo == START_FRAME_EXT_V1 ? sizeof(FeedbackFrameExtV1)
                                              : sizeof(FeedbackFrameExt);
    rxIdx_ = 2;
    return false;
  }
  if (rxIdx_ < 2) return false;  // waiting for a start word

  rx_.bytes[rxIdx_++] = b;
  if (rxIdx_ < rxSize_) return false;

  rxIdx_ = 0;
  const bool ok = rxSize_ == sizeof(FeedbackFrame)        ? checksumOf(rx_.legacy) == rx_.legacy.checksum
                  : rxSize_ == sizeof(FeedbackFrameExtV1) ? checksumOf(rx_.extV1) == rx_.extV1.checksum
                                                          : checksumOf(rx_.ext) == rx_.ext.checksum;
  if (!ok) {
    badFrames_++;
    return false;
  }
  decode();
  return true;
}

void FeedbackParser::decode() {
  Feedback f;
  if (rxSize_ == sizeof(FeedbackFrame)) {
    const FeedbackFrame& r = rx_.legacy;
    f.cmd1 = r.cmd1;
    f.cmd2 = r.cmd2;
    f.speedR = r.speedR;
    f.speedL = r.speedL;
    f.batVoltage = r.batVoltage;
    f.boardTemp = r.boardTemp;
  } else {
    // The earlier extended frame is the same as the current one up to status.
    const FeedbackFrameExt& r = rx_.ext;
    f.cmd1 = r.cmd1;
    f.cmd2 = r.cmd2;
    f.speedR = r.speedR;
    f.speedL = r.speedL;
    f.batVoltage = r.batVoltage;
    f.boardTemp = r.boardTemp;
    f.extended = true;
    f.hallR = r.hallR;
    f.hallL = r.hallL;
    f.currR = r.currR;
    f.currL = r.currL;
    f.errL = static_cast<uint8_t>(r.motorErr & 0xFF);
    f.errR = static_cast<uint8_t>(r.motorErr >> 8);
    f.motorsEnabled = (r.status & 0x01) != 0;
    f.commandTimeout = (r.status & 0x02) != 0;
    f.hallErrors = static_cast<uint8_t>(r.status >> 8);
    if (rxSize_ == sizeof(FeedbackFrameExt)) {
      f.edgeTimes = true;
      f.tick = r.tick;
      f.edgeAgeR = r.edgeAgeR;
      f.edgeAgeL = r.edgeAgeL;
      f.hallPosL = static_cast<uint8_t>((r.status >> 2) & 7);
      f.hallPosR = static_cast<uint8_t>((r.status >> 5) & 7);
    }
  }
  feedback_ = f;
}

}  // namespace hoverboard_protocol
