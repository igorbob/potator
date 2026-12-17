#include "angle_sensor.h"

#include "config.h"

namespace {

constexpr double DEG_PER_TICK =
    360.0 / 4096 / config::SENSOR_REVS_PER_PLATFORM_REV * (config::SENSOR_INVERT ? -1 : 1);

// AS5600 STATUS register bits.
constexpr uint8_t STATUS_MH = 0x08;  // magnet too strong
constexpr uint8_t STATUS_ML = 0x10;  // magnet too weak
constexpr uint8_t STATUS_MD = 0x20;  // magnet detected

constexpr uint32_t I2C_TIMEOUT_MS = 5;
constexpr uint32_t RETRY_INTERVAL_MS = 1000;

}  // namespace

AngleSensor::AngleSensor(TwoWire& wire) : wire_(wire), as5600_(&wire), tracker_(DEG_PER_TICK) {}

void AngleSensor::startBus() {
  wire_.begin(sda_, scl_, hz_);
  // A stuck bus must not stall the control loop for the default 50 ms per read.
  wire_.setTimeOut(I2C_TIMEOUT_MS);
}

bool AngleSensor::begin(int sda, int scl, uint32_t hz) {
  sda_ = sda;
  scl_ = scl;
  hz_ = hz;
  startBus();
  present_ = as5600_.begin();
  if (!present_) {
    Serial.println("[sensor] AS5600 not found on I2C");
    return false;
  }
  readStatus(millis());
  Serial.printf("[sensor] AS5600 found, magnet: %s\n", magnetName(magnet_));
  return true;
}

void AngleSensor::countError(uint32_t nowMs) {
  readErrors_++;
  errorRun_++;
  if (errorRun_ >= config::SENSOR_BUS_RESET_ERRORS &&
      nowMs - lastBusResetMs_ >= RETRY_INTERVAL_MS) {
    lastBusResetMs_ = nowMs;
    errorRun_ = 0;
    busResets_++;
    Serial.println("[sensor] reads keep failing, restarting I2C");
    wire_.end();
    startBus();
  }
}

bool AngleSensor::readRaw(uint16_t& raw) {
  raw = as5600_.rawAngle();
  if (as5600_.lastError() != AS5600_OK) return false;
  errorRun_ = 0;
  return true;
}

void AngleSensor::readStatus(uint32_t nowMs) {
  lastStatusMs_ = nowMs;
  const uint8_t st = as5600_.readStatus();
  if (as5600_.lastError() != AS5600_OK) {
    countError(nowMs);
    return;  // keep the previous magnet state
  }
  if (!(st & STATUS_MD)) magnet_ = Magnet::Missing;
  else if (st & STATUS_ML) magnet_ = Magnet::TooWeak;
  else if (st & STATUS_MH) magnet_ = Magnet::TooStrong;
  else magnet_ = Magnet::Ok;
}

void AngleSensor::update(uint32_t nowMs, float dt) {
  if (!present_) {
    // Look again now and then, e.g. when the sensor was plugged in after boot.
    if (nowMs - lastStatusMs_ >= RETRY_INTERVAL_MS) {
      lastStatusMs_ = nowMs;
      present_ = as5600_.isConnected();
      if (present_) Serial.println("[sensor] AS5600 found");
    }
    ok_ = false;
    return;
  }

  if (nowMs - lastStatusMs_ >= config::SENSOR_STATUS_INTERVAL_MS) readStatus(nowMs);

  uint16_t raw;
  const bool good = readRaw(raw);
  if (!good) countError(nowMs);
  tracker_.update(nowMs, dt, good ? &raw : nullptr);

  ok_ = tracker_.fresh(nowMs) && magnet_ != Magnet::Missing;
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
