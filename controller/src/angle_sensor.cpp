#include "angle_sensor.h"

#include "config.h"

namespace {

constexpr int32_t TICKS_PER_REV = 4096;
constexpr double DEG_PER_TICK =
    360.0 / TICKS_PER_REV / config::SENSOR_REVS_PER_PLATFORM_REV * (config::SENSOR_INVERT ? -1 : 1);

// AS5600 STATUS register bits.
constexpr uint8_t STATUS_MH = 0x08;  // magnet too strong
constexpr uint8_t STATUS_ML = 0x10;  // magnet too weak
constexpr uint8_t STATUS_MD = 0x20;  // magnet detected

}  // namespace

bool AngleSensor::begin(int sda, int scl, uint32_t hz) {
  wire_.begin(sda, scl, hz);
  // A stuck bus must not stall the control loop for the default 50 ms per read.
  wire_.setTimeOut(5);
  present_ = as5600_.begin();
  if (!present_) {
    Serial.println("[sensor] AS5600 not found on I2C");
    return false;
  }
  readStatus(millis());
  Serial.printf("[sensor] AS5600 found, magnet: %s\n", magnetName(magnet_));
  return true;
}

void AngleSensor::setBandwidth(float hz) {
  // Critically damped second-order tracking loop.
  const float w = 2.0f * PI * hz;
  kpObs_ = 2.0f * w;
  kiObs_ = w * w;
}

bool AngleSensor::readRaw(uint16_t& raw) {
  raw = as5600_.rawAngle();
  if (as5600_.lastError() != AS5600_OK) {
    readErrors_++;
    return false;
  }
  return true;
}

void AngleSensor::readStatus(uint32_t nowMs) {
  lastStatusMs_ = nowMs;
  const uint8_t st = as5600_.readStatus();
  if (as5600_.lastError() != AS5600_OK) {
    readErrors_++;
    return;  // keep the previous magnet state; read failures are handled by readRaw
  }
  if (!(st & STATUS_MD)) magnet_ = Magnet::Missing;
  else if (st & STATUS_ML) magnet_ = Magnet::TooWeak;
  else if (st & STATUS_MH) magnet_ = Magnet::TooStrong;
  else magnet_ = Magnet::Ok;
}

void AngleSensor::update(uint32_t nowMs, float dt) {
  if (!present_) {
    // Retry occasionally, e.g. when the sensor was plugged in after boot.
    if (nowMs - lastStatusMs_ >= 1000) {
      lastStatusMs_ = nowMs;
      present_ = as5600_.isConnected();
      if (present_) Serial.println("[sensor] AS5600 found");
    }
    ok_ = false;
    return;
  }

  if (nowMs - lastStatusMs_ >= config::SENSOR_STATUS_INTERVAL_MS) readStatus(nowMs);

  uint16_t raw;
  bool good = readRaw(raw);

  if (good && !haveReading_) {
    // First reading: start the multi-turn count at the absolute angle.
    lastRaw_ = raw;
    ticks_ = raw;
    position_ = ticks_ * DEG_PER_TICK;
    posEst_ = position_;
    velEst_ = 0.0f;
    haveReading_ = true;
    lastGoodMs_ = nowMs;
  } else if (good) {
    int32_t delta = (int32_t)raw - (int32_t)lastRaw_;
    if (delta > TICKS_PER_REV / 2) delta -= TICKS_PER_REV;
    if (delta < -TICKS_PER_REV / 2) delta += TICKS_PER_REV;

    if (abs(delta) > config::SENSOR_MAX_STEP_TICKS &&
        glitchRun_ < config::SENSOR_MAX_GLITCHES_IN_A_ROW) {
      glitchRun_++;
      glitches_++;
      good = false;
    } else {
      glitchRun_ = 0;
      lastRaw_ = raw;
      ticks_ += delta;
      position_ = ticks_ * DEG_PER_TICK;
      lastGoodMs_ = nowMs;
    }
  }

  if (haveReading_) {
    // Predict, then correct with the measurement when there is one.
    posEst_ += velEst_ * dt;
    if (good) {
      const float err = (float)(position_ - posEst_);
      posEst_ += kpObs_ * err * dt;
      velEst_ += kiObs_ * err * dt;
    }
  }

  ok_ = haveReading_ && (nowMs - lastGoodMs_) <= config::SENSOR_FAULT_MS &&
        magnet_ != Magnet::Missing;
}

const char* AngleSensor::magnetName(Magnet m) {
  switch (m) {
    case Magnet::Unknown: return "unknown";
    case Magnet::Ok: return "ok";
    case Magnet::Missing: return "missing";
    case Magnet::TooWeak: return "too weak";
    case Magnet::TooStrong: return "too strong";
  }
  return "?";
}
