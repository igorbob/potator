#include "hoverboard.h"

#include "config.h"

namespace {
constexpr size_t NUM_BAUDS = sizeof(config::HOVER_BAUDS) / sizeof(config::HOVER_BAUDS[0]);
}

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
  rxIdx_ = 0;
}

void Hoverboard::sendTorque(int16_t torque) {
  CommandFrame f;
  f.start = START_FRAME;
  f.cmd1 = torque;
  f.cmd2 = -torque;
  f.checksum = f.start ^ f.cmd1 ^ f.cmd2;
  port_.write(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

void Hoverboard::poll(uint32_t now) {
  auto* buf = reinterpret_cast<uint8_t*>(&rx_);

  while (port_.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(port_.read());
    const uint16_t lastTwo = (static_cast<uint16_t>(b) << 8) | prevByte_;
    prevByte_ = b;

    if (lastTwo == START_FRAME) {
      // Start of a new frame (resync even if we were mid-frame).
      buf[0] = START_FRAME & 0xFF;
      buf[1] = START_FRAME >> 8;
      rxIdx_ = 2;
      continue;
    }

    if (rxIdx_ < 2) continue;  // waiting for a start frame

    buf[rxIdx_++] = b;
    if (rxIdx_ == sizeof(FeedbackFrame)) {
      handleFrame(now);
      rxIdx_ = 0;
    }
  }

  // No valid feedback at this rate for a while: try the next one.
  const uint32_t lastGood = max(lastFeedbackMs_, baudSetMs_);
  if (NUM_BAUDS > 1 && !connected(now) &&
      now - lastGood > config::HOVER_BAUD_PROBE_MS) {
    setBaudIndex(baudIndex_ + 1, now);
  }
}

void Hoverboard::handleFrame(uint32_t now) {
  const uint16_t checksum = rx_.start ^ rx_.cmd1 ^ rx_.cmd2 ^ rx_.speedR ^ rx_.speedL ^
                            rx_.batVoltage ^ rx_.boardTemp ^ rx_.cmdLed;
  if (rx_.start != START_FRAME || checksum != rx_.checksum) {
    badFrames_++;
    return;
  }

  feedback_.cmd1 = rx_.cmd1;
  feedback_.cmd2 = rx_.cmd2;
  feedback_.speedR = rx_.speedR;
  feedback_.speedL = rx_.speedL;
  feedback_.batVoltage = rx_.batVoltage;
  feedback_.boardTemp = rx_.boardTemp;
  feedback_.cmdLed = rx_.cmdLed;
  goodFrames_++;
  if (!everReceived_ || now - lastFeedbackMs_ > config::HOVER_LINK_TIMEOUT_MS) {
    Serial.printf("[%s] link up at %lu baud\n", name_, (unsigned long)baud_);
  }
  lastFeedbackMs_ = now;
  everReceived_ = true;
}

bool Hoverboard::connected(uint32_t now) const {
  return everReceived_ && (now - lastFeedbackMs_) <= config::HOVER_LINK_TIMEOUT_MS;
}
