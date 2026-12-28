#include "hoverboard.h"

#include "config.h"

namespace {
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

void Hoverboard::sendTorque(int16_t torque) {
  const auto f = hoverboard_protocol::makeCommand(torque, -torque);
  port_.write(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

void Hoverboard::takeCounts(const Feedback& fb) {
  using hoverboard_protocol::counterDelta;
  if (!fb.extended) {
    countsValid_ = false;
    return;
  }
  const uint16_t hall[2] = {fb.hallL, fb.hallR};
  for (int s = 0; s < 2; s++) {
    counts_[s] = countsValid_ ? counts_[s] + counterDelta(hall[s], lastHall_[s]) : 0;
    lastHall_[s] = hall[s];
  }
  countsValid_ = true;
}

void Hoverboard::poll(uint32_t now) {
  // After a link loss the counters may have restarted (board reset): start over.
  if (!connected(now)) countsValid_ = false;

  // Read only what is there now, so this can never spin: the UART driver has been seen to
  // report bytes available that read() then can't return (after a receive buffer overflow),
  // which hung the controller until the watchdog reset it.
  int pending = port_.available();
  while (pending-- > 0) {
    const int c = port_.read();
    if (c < 0) {
      // The driver's count is out of step with its buffer: clear it and start over.
      rxResets_++;
      port_.flush(false);
      parser_.reset();
      break;
    }
    if (!parser_.push(static_cast<uint8_t>(c))) continue;

    goodFrames_++;
    if (!connected(now)) {
      Serial.printf("[%s] link up at %lu baud, %s feedback\n", name_, (unsigned long)baud_,
                    parser_.feedback().extended ? "extended" : "upstream");
    }
    lastFeedbackMs_ = now;
    lastFeedbackUs_ = micros();
    everReceived_ = true;
    takeCounts(parser_.feedback());
  }

  // No valid feedback at this rate for a while: try the next one. (Once disconnected, the
  // last frame is always older than the probe time, so only the time at this rate counts.)
  if (NUM_BAUDS > 1 && !connected(now) && now - baudSetMs_ > config::HOVER_BAUD_PROBE_MS) {
    setBaudIndex(baudIndex_ + 1, now);
  }
}

uint32_t Hoverboard::feedbackAgeUs(uint32_t nowUs) const {
  // 10 bits per byte on the wire (8N1).
  const uint32_t sendUs = sizeof(hoverboard_protocol::FeedbackFrameExt) * 10UL * 1000000UL / baud_;
  return nowUs - lastFeedbackUs_ + sendUs;
}

bool Hoverboard::connected(uint32_t now) const {
  return everReceived_ && (now - lastFeedbackMs_) <= config::HOVER_LINK_TIMEOUT_MS;
}
