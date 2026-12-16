#include "settings.h"

#include <Preferences.h>

#include "config.h"

namespace {

constexpr const char* NVS_NAMESPACE = "rotato";
// Each struct is stored as one blob together with its layout version. Bump a version when
// the struct changes, so stale blobs are ignored instead of misread.
constexpr const char* KEY_TUNING = "tuning";
constexpr const char* KEY_PROGRAM = "program";
constexpr const char* KEY_ZERO = "zero";
constexpr uint8_t TUNING_VERSION = 1;
constexpr uint8_t PROGRAM_VERSION = 2;  // 1 was the open-loop firmware (speed in torque units)

template <typename T>
struct Blob {
  uint8_t version;
  T value;
};

template <typename T>
bool loadBlob(Preferences& prefs, const char* key, uint8_t version, T& out) {
  Blob<T> blob;
  if (prefs.getBytesLength(key) != sizeof(blob)) return false;
  if (prefs.getBytes(key, &blob, sizeof(blob)) != sizeof(blob)) return false;
  if (blob.version != version) return false;
  out = blob.value;
  return true;
}

template <typename T>
bool saveBlob(Preferences& prefs, const char* key, uint8_t version, const T& value) {
  const Blob<T> blob{version, value};
  return prefs.putBytes(key, &blob, sizeof(blob)) == sizeof(blob);
}

float clampf(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

// Defaults are the gains of the previous single-file firmware, converted from sensor ticks
// to degrees for a magnet on the platform axis (1 deg = 4096/360 ticks).
Tuning Tuning::defaults() {
  Tuning t;
  t.kp = 4.5f;
  t.ki = 1.7f;
  t.kd = 0.1f;
  t.ks = 0.0f;
  t.kv = 0.0f;
  t.torqueMax = 50.0f;
  t.velBandwidthHz = 10.0f;
  t.maxSpeed = 45.0f;
  t.accel = 20.0f;
  t.brakeDecel = 40.0f;
  t.posKp = 2.0f;
  t.posTolerance = 0.5f;
  t.tripSpeed = 130.0f;
  return t;
}

Tuning Tuning::sanitized() const {
  Tuning t = *this;
  t.kp = clampf(t.kp, 0, 100);
  t.ki = clampf(t.ki, 0, 100);
  t.kd = clampf(t.kd, 0, 10);
  t.ks = clampf(t.ks, 0, config::TORQUE_LIMIT);
  t.kv = clampf(t.kv, 0, 50);
  t.torqueMax = clampf(t.torqueMax, 0, config::TORQUE_LIMIT);
  t.velBandwidthHz = clampf(t.velBandwidthHz, 0.5f, config::SENSOR_MAX_BANDWIDTH_HZ);
  t.maxSpeed = clampf(t.maxSpeed, 0.1f, config::SPEED_LIMIT_DPS);
  t.accel = clampf(t.accel, 0.1f, config::ACCEL_LIMIT_DPS2);
  t.brakeDecel = clampf(t.brakeDecel, 0.1f, config::ACCEL_LIMIT_DPS2);
  t.posKp = clampf(t.posKp, 0.01f, 50);
  t.posTolerance = clampf(t.posTolerance, 0.01f, 45);
  // Tripping below max speed would make max speed unreachable.
  t.tripSpeed = clampf(t.tripSpeed, t.maxSpeed * 1.1f, config::SPEED_LIMIT_DPS * 1.5f);
  return t;
}

bool Tuning::operator==(const Tuning& o) const {
  return kp == o.kp && ki == o.ki && kd == o.kd && ks == o.ks && kv == o.kv &&
         torqueMax == o.torqueMax && velBandwidthHz == o.velBandwidthHz &&
         maxSpeed == o.maxSpeed && accel == o.accel && brakeDecel == o.brakeDecel &&
         posKp == o.posKp && posTolerance == o.posTolerance && tripSpeed == o.tripSpeed;
}

Program Program::defaults() {
  return {config::DEFAULT_SPIN_DELAY_S, config::DEFAULT_SPIN_DURATION_S,
          config::DEFAULT_SPIN_SPEED_DPS, config::DEFAULT_SPIN_CYCLES,
          config::DEFAULT_AUTOSTART};
}

Program Program::sanitized() const {
  Program p = *this;
  p.delaySeconds = constrain(p.delaySeconds, 0u, config::MAX_SPIN_DELAY_S);
  p.durationSeconds = constrain(p.durationSeconds, 1u, config::MAX_SPIN_DURATION_S);
  p.speed = clampf(p.speed, -config::SPEED_LIMIT_DPS, config::SPEED_LIMIT_DPS);
  p.cycles = constrain(p.cycles, (uint16_t)0, config::MAX_SPIN_CYCLES);
  return p;
}

bool Program::operator==(const Program& o) const {
  return delaySeconds == o.delaySeconds && durationSeconds == o.durationSeconds &&
         speed == o.speed && cycles == o.cycles && autostart == o.autostart;
}

Settings Settings::defaults() { return {Tuning::defaults(), Program::defaults(), 0.0}; }

namespace settings {

Settings load() {
  Settings s = Settings::defaults();
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/true)) {
    return s;  // namespace doesn't exist yet (first boot)
  }
  loadBlob(prefs, KEY_TUNING, TUNING_VERSION, s.tuning);
  loadBlob(prefs, KEY_PROGRAM, PROGRAM_VERSION, s.program);
  s.zeroOffset = prefs.getDouble(KEY_ZERO, 0.0);
  prefs.end();

  s.tuning = s.tuning.sanitized();
  s.program = s.program.sanitized();
  if (!isfinite(s.zeroOffset)) s.zeroOffset = 0.0;
  return s;
}

bool save(const Settings& s) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) return false;
  bool ok = saveBlob(prefs, KEY_TUNING, TUNING_VERSION, s.tuning);
  ok &= saveBlob(prefs, KEY_PROGRAM, PROGRAM_VERSION, s.program);
  ok &= prefs.putDouble(KEY_ZERO, s.zeroOffset) > 0;
  prefs.end();
  return ok;
}

}  // namespace settings
