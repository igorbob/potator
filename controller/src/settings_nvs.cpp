// Persistence of Settings in NVS (the ESP32's key-value flash storage).

#include <Preferences.h>
#include <math.h>

#include "settings.h"

namespace {

constexpr const char* NVS_NAMESPACE = "rotato";
// Each struct is stored as one blob together with its layout version. Bump a version when
// the struct changes, so stale blobs are ignored instead of misread.
constexpr const char* KEY_TUNING = "tuning";
constexpr const char* KEY_PROGRAM = "program";
constexpr const char* KEY_ZERO = "zero";
constexpr const char* KEY_WHEELS = "wheels";
constexpr uint8_t TUNING_VERSION = 2;  // 1: without ka and ks_blend
constexpr uint8_t PROGRAM_VERSION = 2;  // 1 was the open-loop firmware (speed in torque units)
constexpr uint8_t WHEELS_VERSION = 1;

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

// Tuning as stored by layout version 1, to carry it over.
struct TuningV1 {
  float kp, ki, kd, ks, kv, torqueMax, velBandwidthHz, maxSpeed, accel, brakeDecel, posKp,
      posTolerance, tripSpeed;
};

bool loadTuning(Preferences& prefs, Tuning& out) {
  if (loadBlob(prefs, KEY_TUNING, TUNING_VERSION, out)) return true;
  TuningV1 v1;
  if (!loadBlob(prefs, KEY_TUNING, 1, v1)) return false;
  out = Tuning::defaults();  // the fields v1 did not have
  out.kp = v1.kp;
  out.ki = v1.ki;
  out.kd = v1.kd;
  out.ks = v1.ks;
  out.kv = v1.kv;
  out.torqueMax = v1.torqueMax;
  out.velBandwidthHz = v1.velBandwidthHz;
  out.maxSpeed = v1.maxSpeed;
  out.accel = v1.accel;
  out.brakeDecel = v1.brakeDecel;
  out.posKp = v1.posKp;
  out.posTolerance = v1.posTolerance;
  out.tripSpeed = v1.tripSpeed;
  return true;
}

}  // namespace

namespace settings {

Settings load() {
  Settings s = Settings::defaults();
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/true)) {
    return s;  // namespace doesn't exist yet (first boot)
  }
  loadTuning(prefs, s.tuning);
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

WheelRatios loadWheelRatios() {
  WheelRatios r{};
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/true)) return r;
  if (!loadBlob(prefs, KEY_WHEELS, WHEELS_VERSION, r)) r = WheelRatios{};
  prefs.end();
  return r;  // Odometry::setRatios checks the values
}

bool saveWheelRatios(const WheelRatios& r) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) return false;
  const bool ok = saveBlob(prefs, KEY_WHEELS, WHEELS_VERSION, r);
  prefs.end();
  return ok;
}

}  // namespace settings
