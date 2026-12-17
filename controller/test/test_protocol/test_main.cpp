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

// Push bytes; returns how many complete valid frames they produced.
int pushAll(FeedbackParser& p, const uint8_t* data, size_t len) {
  int frames = 0;
  for (size_t i = 0; i < len; i++) frames += p.push(data[i]);
  return frames;
}

int pushFrame(FeedbackParser& p, const FeedbackFrame& f) {
  return pushAll(p, reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

}  // namespace

void test_frame_sizes_match_the_firmware() {
  TEST_ASSERT_EQUAL(8, sizeof(CommandFrame));
  TEST_ASSERT_EQUAL(18, sizeof(FeedbackFrame));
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
  TEST_ASSERT_EQUAL_INT16(3612, p.frame().batVoltage);
  TEST_ASSERT_EQUAL_INT16(-35, p.frame().speedR);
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
  RUN_TEST(test_back_to_back_frames);
  RUN_TEST(test_reset_drops_a_partial_frame);
  return UNITY_END();
}
