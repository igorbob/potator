#include "hoverboard.h"

#include "config.h"
#include "crash_log.h"

namespace {
// Breadcrumbs for crash_log: 0xB<board digit><step>, e.g. 0xB12 = HB1 reading a byte.
enum Step : uint32_t { Available = 1, Read = 2, Flush = 3, Parse = 4, Baud = 5, Write = 6, Idle = 0xF };
// The board tick rate is measured over this long (arrival times jitter by ~1 ms).
constexpr uint32_t TICK_RATE_WINDOW_US = 10000000;
constexpr size_t NUM_BAUDS = sizeof(config::HOVER_BAUDS) / sizeof(config::HOVER_BAUDS[0]);
static_assert(config::HOVER_BAUD_PROBE_MS <= config::HOVER_LINK_TIMEOUT_MS,
              "the baud search in poll() assumes this");
}  // namespace

Hoverboard::Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name)
    : port_(port), rxPin_(rxPin), txPin_(txPin), name_(name) {}

void Hoverboard::begin(uint32_t now) {
  baudIndex_ = 0;
  baud_ = config::HOVER_BAUDS[0];
  baudSetMs_ = now;
  // Room for ~180 ms of feedback at 115200 baud, so a flash write (settings, wheel ratios),
  // which holds up the CPU, does not overflow it. Must be set before begin().
  port_.setRxBufferSize(2048);
  port_.begin(baud_, SERIAL_8N1, rxPin_, txPin_);
}

void Hoverboard::setBaudIndex(size_t index, uint32_t now) {
  baudIndex_ = index % NUM_BAUDS;
  baud_ = config::HOVER_BAUDS[baudIndex_];
  baudSetMs_ = now;
  port_.updateBaudRate(baud_);
  // Bytes received at the old rate are garbage.
  port_.flush(false);
  parser_.reset();
}

void Hoverboard::crumb(uint32_t step) const {
  crash_log::setDetail(0xB00u | static_cast<uint32_t>(name_[2] & 0xF) << 4 | step);
}

void Hoverboard::sendTorque(int16_t torque) {
  const auto f = hoverboard_protocol::makeCommand(torque, -torque);
  crumb(Write);
  port_.write(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
  crumb(Idle);
}

void Hoverboard::takeCounts(const Feedback& fb, uint32_t arrivalUs) {
  using namespace hoverboard_protocol;
  if (!fb.extended) {
    countsValid_ = false;
    return;
  }
  // The edge timing starts over with the counts, and when the frame kind changes.
  const bool restart = !countsValid_ || fb.edgeTimes != timed_;
  const uint16_t hall[2] = {fb.hallL, fb.hallR};
  for (int s = 0; s < 2; s++) {
    counts_[s] = countsValid_ ? counts_[s] + counterDelta(hall[s], lastHall_[s]) : 0;
    lastHall_[s] = hall[s];
  }
  countsValid_ = true;
  timed_ = fb.edgeTimes;
  if (!timed_) return;

  // Board clock: frames are ~10 ms apart, so the 16-bit tick (4 s round) unwraps safely.
  ticks_ = restart ? 0 : ticks_ + static_cast<uint16_t>(fb.tick - lastTick_);
  lastTick_ = fb.tick;
  const double sampleT = ticks_ / static_cast<double>(BOARD_TICK_HZ);
  const uint16_t age[2] = {fb.edgeAgeL, fb.edgeAgeR};
  for (int s = 0; s < 2; s++) {
    if (restart) timing_[s].reset();
    timing_[s].update(counts_[s], sampleT,
                      age[s] == EDGE_AGE_UNKNOWN ? -1.0 : age[s] / static_cast<double>(BOARD_TICK_HZ));
  }

  if (restart || !rateStarted_) {
    rateTicks0_ = ticks_;
    rateUs0_ = arrivalUs;
    rateStarted_ = true;
  } else if (arrivalUs - rateUs0_ >= TICK_RATE_WINDOW_US) {
    const float rate = static_cast<float>(ticks_ - rateTicks0_) * 1e6f / (arrivalUs - rateUs0_);
    tickRate_ = tickRate_ == 0.0f ? rate : 0.7f * tickRate_ + 0.3f * rate;
    rateTicks0_ = ticks_;
    rateUs0_ = arrivalUs;
  }
}

float Hoverboard::wheelFraction(Side s, uint32_t nowUs) const {
  if (!timed_) return 0.5f;
  // The frame was filled feedbackAgeUs ago, by our clock.
  const double t = ticks_ / static_cast<double>(hoverboard_protocol::BOARD_TICK_HZ) +
                   feedbackAgeUs(nowUs) * 1e-6;
  return timing_[s].fraction(t);
}

void Hoverboard::poll(uint32_t now) {
  // After a link loss the counters may have restarted (board reset): start over.
  if (!connected(now)) {
    countsValid_ = false;
    rateStarted_ = false;
  }

  // Read only what is there now, so this can never spin: the UART driver has been seen to
  // report bytes available that read() then can't return (after a receive buffer overflow),
  // which hung the controller until the watchdog reset it.
  crumb(Available);
  int pending = port_.available();
  while (pending-- > 0) {
    crumb(Read);
    const int c = port_.read();
    if (c < 0) {
      // The driver's count is out of step with its buffer: clear it and start over.
      rxResets_++;
      crumb(Flush);
      port_.flush(false);
      parser_.reset();
      break;
    }
    crumb(Parse);
    if (!parser_.push(static_cast<uint8_t>(c))) continue;

    goodFrames_++;
    if (!connected(now)) {
      Serial.printf("[%s] link up at %lu baud, %s feedback\n", name_, (unsigned long)baud_,
                    parser_.feedback().extended ? "extended" : "upstream");
    }
    lastFeedbackMs_ = now;
    lastFeedbackUs_ = micros();
    everReceived_ = true;
    takeCounts(parser_.feedback(), lastFeedbackUs_);
  }

  // No valid feedback at this rate for a while: try the next one. (Once disconnected, the
  // last frame is always older than the probe time, so only the time at this rate counts.)
  if (NUM_BAUDS > 1 && !connected(now) && now - baudSetMs_ > config::HOVER_BAUD_PROBE_MS) {
    crumb(Baud);
    setBaudIndex(baudIndex_ + 1, now);
  }
  crumb(Idle);
}

uint32_t Hoverboard::feedbackAgeUs(uint32_t nowUs) const {
  // 10 bits per byte on the wire (8N1).
  const uint32_t frameBytes = timed_ ? sizeof(hoverboard_protocol::FeedbackFrameExt)
                                     : sizeof(hoverboard_protocol::FeedbackFrameExtV1);
  const uint32_t sendUs = frameBytes * 10UL * 1000000UL / baud_;
  return nowUs - lastFeedbackUs_ + sendUs;
}

bool Hoverboard::connected(uint32_t now) const {
  return everReceived_ && (now - lastFeedbackMs_) <= config::HOVER_LINK_TIMEOUT_MS;
}
