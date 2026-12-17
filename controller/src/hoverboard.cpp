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
  port_.begin(baud_, SERIAL_8N1, rxPin_, txPin_);
}

void Hoverboard::setBaudIndex(size_t index, uint32_t now) {
  baudIndex_ = index % NUM_BAUDS;
  baud_ = config::HOVER_BAUDS[baudIndex_];
  baudSetMs_ = now;
  port_.updateBaudRate(baud_);
  // Bytes received at the old rate are garbage.
  while (port_.available() > 0) port_.read();
  parser_.reset();
}

void Hoverboard::sendTorque(int16_t torque) {
  const auto f = hoverboard_protocol::makeCommand(torque, -torque);
  port_.write(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

void Hoverboard::poll(uint32_t now) {
  while (port_.available() > 0) {
    if (!parser_.push(static_cast<uint8_t>(port_.read()))) continue;

    goodFrames_++;
    if (!connected(now)) Serial.printf("[%s] link up at %lu baud\n", name_, (unsigned long)baud_);
    lastFeedbackMs_ = now;
    everReceived_ = true;
  }

  // No valid feedback at this rate for a while: try the next one. (Once disconnected, the
  // last frame is always older than the probe time, so only the time at this rate counts.)
  if (NUM_BAUDS > 1 && !connected(now) && now - baudSetMs_ > config::HOVER_BAUD_PROBE_MS) {
    setBaudIndex(baudIndex_ + 1, now);
  }
}

bool Hoverboard::connected(uint32_t now) const {
  return everReceived_ && (now - lastFeedbackMs_) <= config::HOVER_LINK_TIMEOUT_MS;
}
