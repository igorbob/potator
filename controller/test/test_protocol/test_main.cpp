// Hoverboard serial protocol: command encoding and feedback parsing.

#include <string.h>
#include <unity.h>

#include "hoverboard_protocol.h"

using namespace hoverboard_protocol;

void setUp() {}
void tearDown() {}

namespace {

FeedbackFrame sampleFeedback() {
  FeedbackFrame f;
  f.start = START_FRAME;
  f.cmd1 = 120;
  f.cmd2 = -120;
  f.speedR = -35;
  f.speedL = 36;
  f.batVoltage = 3612;
  f.boardTemp = 254;
  f.cmdLed = 0;
  f.checksum = checksumOf(f);
  return f;
}

FeedbackFrameExt sampleExt() {
  FeedbackFrameExt f;
  f.start = START_FRAME_EXT;
  f.cmd1 = 200;
  f.cmd2 = -200;
  f.speedR = 40;
  f.speedL = -41;
  f.hallR = 65530;
  f.hallL = 12;
  f.currR = 250;
  f.currL = -310;
  f.batVoltage = 3598;
  f.boardTemp = 301;
  f.motorErr = 0x0400;  // right motor: error 4
  // enabled, no timeout, left hall position 4, right 2, 3 hall errors
  f.status = 0x0301 | (4 << 2) | (2 << 5);
  f.tick = 61000;
  f.edgeAgeR = 1234;
  f.edgeAgeL = EDGE_AGE_UNKNOWN;
  f.checksum = checksumOf(f);
  return f;
}

// The extended frame of earlier firmware, without edge times.
FeedbackFrameExtV1 sampleExtV1() {
  FeedbackFrameExtV1 f;
  f.start = START_FRAME_EXT_V1;
  f.cmd1 = 200;
  f.cmd2 = -200;
  f.speedR = 40;
  f.speedL = -41;
  f.hallR = 65530;
  f.hallL = 12;
  f.currR = 250;
  f.currL = -310;
  f.batVoltage = 3598;
  f.boardTemp = 301;
  f.motorErr = 0x0400;
  f.status = 0x0301;
  f.checksum = checksumOf(f);
  return f;
}

template <typename Frame>
int pushFrame(FeedbackParser& p, const Frame& f);

// Push bytes; returns how many complete valid frames they produced.
int pushAll(FeedbackParser& p, const uint8_t* data, size_t len) {
  int frames = 0;
  for (size_t i = 0; i < len; i++) frames += p.push(data[i]);
  return frames;
}

template <typename Frame>
int pushFrame(FeedbackParser& p, const Frame& f) {
  return pushAll(p, reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

}  // namespace

void test_frame_sizes_match_the_firmware() {
  TEST_ASSERT_EQUAL(8, sizeof(CommandFrame));
  TEST_ASSERT_EQUAL(18, sizeof(FeedbackFrame));
  TEST_ASSERT_EQUAL(34, sizeof(FeedbackFrameExt));  // SerialFeedbackExt in main.c
  TEST_ASSERT_EQUAL(28, sizeof(FeedbackFrameExtV1));  // the earlier firmware's
}

void test_command_encoding() {
  const CommandFrame f = makeCommand(300, -300);
  const uint8_t* b = reinterpret_cast<const uint8_t*>(&f);
  // Little endian start word 0xABCD.
  TEST_ASSERT_EQUAL_HEX8(0xCD, b[0]);
  TEST_ASSERT_EQUAL_HEX8(0xAB, b[1]);
  TEST_ASSERT_EQUAL_HEX16((uint16_t)(0xABCD ^ (uint16_t)300 ^ (uint16_t)-300), f.checksum);
}

void test_parses_a_valid_frame() {
  FeedbackParser p;
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleFeedback()));
  TEST_ASSERT_EQUAL_INT16(3612, p.feedback().batVoltage);
  TEST_ASSERT_EQUAL_INT16(-35, p.feedback().speedR);
  TEST_ASSERT_EQUAL_UINT32(0, p.badFrames());
}

void test_rejects_a_bad_checksum() {
  FeedbackParser p;
  FeedbackFrame f = sampleFeedback();
  f.boardTemp++;
  TEST_ASSERT_EQUAL(0, pushFrame(p, f));
  TEST_ASSERT_EQUAL_UINT32(1, p.badFrames());
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleFeedback()));
}

void test_skips_garbage_and_resyncs_mid_frame() {
  FeedbackParser p;
  const uint8_t junk[] = {0x00, 0xFF, 0x13, 0xCD};
  TEST_ASSERT_EQUAL(0, pushAll(p, junk, sizeof(junk)));
  // A frame cut off halfway, then a whole one: the new start word restarts the parser.
  const FeedbackFrame f = sampleFeedback();
  TEST_ASSERT_EQUAL(0, pushAll(p, reinterpret_cast<const uint8_t*>(&f), 9));
  TEST_ASSERT_EQUAL(1, pushFrame(p, f));
}

void test_parses_an_extended_frame() {
  FeedbackParser p;
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleExt()));
  const Feedback& f = p.feedback();
  TEST_ASSERT_TRUE(f.extended);
  TEST_ASSERT_EQUAL_INT16(-41, f.speedL);
  TEST_ASSERT_EQUAL_UINT16(65530, f.hallR);
  TEST_ASSERT_EQUAL_UINT16(12, f.hallL);
  TEST_ASSERT_EQUAL_INT16(-310, f.currL);
  TEST_ASSERT_EQUAL_INT16(3598, f.batVoltage);
  TEST_ASSERT_EQUAL_UINT8(0, f.errL);
  TEST_ASSERT_EQUAL_UINT8(4, f.errR);
  TEST_ASSERT_TRUE(f.motorsEnabled);
  TEST_ASSERT_FALSE(f.commandTimeout);
  TEST_ASSERT_EQUAL_UINT8(3, f.hallErrors);
  TEST_ASSERT_TRUE(f.edgeTimes);
  TEST_ASSERT_EQUAL_UINT16(61000, f.tick);
  TEST_ASSERT_EQUAL_UINT16(1234, f.edgeAgeR);
  TEST_ASSERT_EQUAL_UINT16(EDGE_AGE_UNKNOWN, f.edgeAgeL);
  TEST_ASSERT_EQUAL_UINT8(4, f.hallPosL);
  TEST_ASSERT_EQUAL_UINT8(2, f.hallPosR);
}

void test_parses_an_extended_frame_without_edge_times() {
  FeedbackParser p;
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleExtV1()));
  const Feedback& f = p.feedback();
  TEST_ASSERT_TRUE(f.extended);
  TEST_ASSERT_FALSE(f.edgeTimes);
  TEST_ASSERT_EQUAL_UINT16(65530, f.hallR);
  TEST_ASSERT_EQUAL_INT16(-310, f.currL);
  TEST_ASSERT_EQUAL_UINT8(4, f.errR);
  TEST_ASSERT_EQUAL_UINT8(3, f.hallErrors);
  TEST_ASSERT_EQUAL_UINT16(EDGE_AGE_UNKNOWN, f.edgeAgeR);
  TEST_ASSERT_EQUAL_UINT8(HALL_POS_UNKNOWN, f.hallPosL);
}

void test_mixed_frame_kinds() {
  // A board reflashed while the controller runs: upstream frames, then extended ones.
  FeedbackParser p;
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleFeedback()));
  TEST_ASSERT_FALSE(p.feedback().extended);
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleExtV1()));
  TEST_ASSERT_TRUE(p.feedback().extended);
  TEST_ASSERT_FALSE(p.feedback().edgeTimes);
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleExt()));
  TEST_ASSERT_TRUE(p.feedback().edgeTimes);
  TEST_ASSERT_EQUAL(1, pushFrame(p, sampleFeedback()));
  TEST_ASSERT_FALSE(p.feedback().extended);
  TEST_ASSERT_FALSE(p.feedback().edgeTimes);
  TEST_ASSERT_EQUAL_UINT32(0, p.badFrames());
}

void test_rejects_a_bad_extended_checksum() {
  FeedbackParser p;
  FeedbackFrameExt f = sampleExt();
  f.hallL++;
  TEST_ASSERT_EQUAL(0, pushFrame(p, f));
  TEST_ASSERT_EQUAL_UINT32(1, p.badFrames());
}

void test_counter_delta_wraps() {
  TEST_ASSERT_EQUAL_INT16(10, counterDelta(4, 65530));
  TEST_ASSERT_EQUAL_INT16(-10, counterDelta(65530, 4));
  TEST_ASSERT_EQUAL_INT16(0, counterDelta(777, 777));
}

void test_back_to_back_frames() {
  FeedbackParser p;
  int frames = 0;
  for (int i = 0; i < 10; i++) frames += pushFrame(p, sampleFeedback());
  TEST_ASSERT_EQUAL(10, frames);
}

void test_reset_drops_a_partial_frame() {
  FeedbackParser p;
  const FeedbackFrame f = sampleFeedback();
  const uint8_t* b = reinterpret_cast<const uint8_t*>(&f);
  pushAll(p, b, 10);
  p.reset();
  // The rest of the old frame must not complete anything.
  TEST_ASSERT_EQUAL(0, pushAll(p, b + 10, sizeof(f) - 10));
  TEST_ASSERT_EQUAL(1, pushFrame(p, f));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_frame_sizes_match_the_firmware);
  RUN_TEST(test_command_encoding);
  RUN_TEST(test_parses_a_valid_frame);
  RUN_TEST(test_rejects_a_bad_checksum);
  RUN_TEST(test_skips_garbage_and_resyncs_mid_frame);
  RUN_TEST(test_parses_an_extended_frame);
  RUN_TEST(test_parses_an_extended_frame_without_edge_times);
  RUN_TEST(test_mixed_frame_kinds);
  RUN_TEST(test_rejects_a_bad_extended_checksum);
  RUN_TEST(test_counter_delta_wraps);
  RUN_TEST(test_back_to_back_frames);
  RUN_TEST(test_reset_drops_a_partial_frame);
  return UNITY_END();
}
