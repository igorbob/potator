#pragma once

#include <stddef.h>
#include <stdint.h>

// Serial protocol of hoverboard-firmware/ (VARIANT_USART). Pure logic, no I/O.
//
// Frames are little endian and packed; checksum = XOR of all preceding 16-bit words.
//   command   -> start(0xABCD) cmd1 cmd2 checksum
//   feedback  <- start(0xABCD) cmd1 cmd2 speedR speedL batVoltage boardTemp cmdLed checksum
//                (upstream firmware)
//   extended  <- start(0xABCF) cmd1 cmd2 speedR speedL hallR hallL currR currL batVoltage
//                boardTemp motorErr status tick edgeAgeR edgeAgeL checksum
//                (hoverboard-firmware/ with FEEDBACK_EXTENDED: SerialFeedbackExt in main.c)
//   extended without edge times <- start(0xABCE): the same up to status (earlier firmware)
// With TANK_STEERING, cmd1 drives the left wheel and cmd2 the right wheel. The board sends
// feedback every 10 ms on its own. All feedback kinds are accepted, so boards can be
// reflashed one at a time.
namespace hoverboard_protocol {

constexpr uint16_t START_FRAME = 0xABCD;
constexpr uint16_t START_FRAME_EXT_V1 = 0xABCE;  // without edge times
constexpr uint16_t START_FRAME_EXT = 0xABCF;

// The board's tick: one motor interrupt (PWM_FREQ in the firmware's config.h).
constexpr float BOARD_TICK_HZ = 16000.0f;
constexpr uint16_t EDGE_AGE_UNKNOWN = 0xFFFF;  // no edge yet, or longer ago than a uint16 of ticks
constexpr uint8_t HALL_POS_UNKNOWN = 7;

// Hall edges per wheel turn: 15 pole pairs x 6 edges.
constexpr int HALL_EDGES_PER_WHEEL_REV = 90;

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

struct __attribute__((packed)) FeedbackFrameExtV1 {
  uint16_t start;
  int16_t cmd1;
  int16_t cmd2;
  int16_t speedR;
  int16_t speedL;
  uint16_t hallR;
  uint16_t hallL;
  int16_t currR;
  int16_t currL;
  int16_t batVoltage;
  int16_t boardTemp;
  uint16_t motorErr;
  uint16_t status;
  uint16_t checksum;
};

struct __attribute__((packed)) FeedbackFrameExt {
  uint16_t start;
  int16_t cmd1;
  int16_t cmd2;
  int16_t speedR;      // wheel rpm
  int16_t speedL;
  uint16_t hallR;      // hall edges, wrapping, same sign as the speed
  uint16_t hallL;
  int16_t currR;       // DC link current, amps * 100
  int16_t currL;
  int16_t batVoltage;  // volts * 100
  int16_t boardTemp;   // degC * 10
  uint16_t motorErr;   // low byte left error code, high byte right
  uint16_t status;     // bit 0 motors enabled, bit 1 command timeout, bits 2-4 left hall
                       // position (0..5, 7 unknown), bits 5-7 right; high byte hall errors
  uint16_t tick;       // board ticks (BOARD_TICK_HZ), wrapping, when the frame was filled
  uint16_t edgeAgeR;   // ticks since the wheel's last counted hall edge (EDGE_AGE_UNKNOWN)
  uint16_t edgeAgeL;
  uint16_t checksum;
};

// Feedback from either frame kind.
struct Feedback {
  int16_t cmd1 = 0;
  int16_t cmd2 = 0;
  int16_t speedR = 0;      // wheel rpm
  int16_t speedL = 0;
  int16_t batVoltage = 0;  // volts * 100
  int16_t boardTemp = 0;   // degC * 10

  // Only in extended frames:
  bool extended = false;
  uint16_t hallR = 0;      // hall edge counters, wrapping
  uint16_t hallL = 0;
  int16_t currR = 0;       // amps * 100
  int16_t currL = 0;
  uint8_t errR = 0;        // motor error code (0 = none; see the firmware's z_errCode)
  uint8_t errL = 0;
  bool motorsEnabled = false;
  bool commandTimeout = false;  // the board hears no valid commands
  uint8_t hallErrors = 0;       // invalid hall states / skipped steps, wrapping

  // Only in extended frames with edge times:
  bool edgeTimes = false;
  uint16_t tick = 0;                       // board ticks, wrapping
  uint16_t edgeAgeR = EDGE_AGE_UNKNOWN;    // ticks
  uint16_t edgeAgeL = EDGE_AGE_UNKNOWN;
  uint8_t hallPosR = HALL_POS_UNKNOWN;
  uint8_t hallPosL = HALL_POS_UNKNOWN;
};

CommandFrame makeCommand(int16_t cmd1, int16_t cmd2);

// XOR of the first `words` 16-bit words of a frame.
uint16_t xorWords(const void* frame, size_t words);

template <typename Frame>
uint16_t checksumOf(const Frame& f) {
  return xorWords(&f, sizeof(Frame) / 2 - 1);
}

// Difference between two readings of a wrapping 16-bit counter, the short way round.
inline int16_t counterDelta(uint16_t now, uint16_t prev) {
  return static_cast<int16_t>(static_cast<uint16_t>(now - prev));
}

// Byte-wise feedback frame receiver for all frame kinds. Resynchronises on every start
// word, so a lost or corrupted byte costs at most one frame.
class FeedbackParser {
 public:
  // Feed one received byte. Returns true when it completes a frame with a valid checksum,
  // which is then available from feedback().
  bool push(uint8_t b);
  // Drop a partly received frame (e.g. after a baud rate change).
  void reset();

  const Feedback& feedback() const { return feedback_; }
  uint32_t badFrames() const { return badFrames_; }

 private:
  void decode();

  union {
    FeedbackFrame legacy;
    FeedbackFrameExtV1 extV1;
    FeedbackFrameExt ext;
    uint8_t bytes[sizeof(FeedbackFrameExt)];
  } rx_{};
  size_t rxIdx_ = 0;   // bytes of rx_ filled; 0 = waiting for a start word
  size_t rxSize_ = 0;  // size of the frame being received
  uint8_t prevByte_ = 0;
  Feedback feedback_;
  uint32_t badFrames_ = 0;
};

}  // namespace hoverboard_protocol
