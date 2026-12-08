#include "hoverboard.h"

#include "config.h"

Hoverboard::Hoverboard(HardwareSerial& port, int rxPin, int txPin, const char* name)
    : port_(port), rxPin_(rxPin), txPin_(txPin), name_(name) {}

void Hoverboard::begin(uint32_t baud) {
  port_.begin(baud, SERIAL_8N1, rxPin_, txPin_);
}

void Hoverboard::sendSpeed(int16_t speed) {
  CommandFrame f;
  f.start = START_FRAME;
  f.motor1 = speed;
  f.motor2 = -speed;
  f.checksum = f.start ^ f.motor1 ^ f.motor2;
  port_.write(reinterpret_cast<const uint8_t*>(&f), sizeof(f));
}

void Hoverboard::poll() {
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
      handleFrame();
      rxIdx_ = 0;
    }
  }
}

void Hoverboard::handleFrame() {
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
  lastFeedbackMs_ = millis();
  everReceived_ = true;
}

bool Hoverboard::connected(uint32_t now) const {
  return everReceived_ && (now - lastFeedbackMs_) <= config::HOVER_LINK_TIMEOUT_MS;
}
