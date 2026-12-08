#include "settings.h"

#include <Preferences.h>

#include "config.h"

namespace {

// Namespace/keys differ from the old firmware ("platform") on purpose, so stale
// values written by older versions are not picked up.
constexpr const char* NVS_NAMESPACE = "rotato";
constexpr const char* KEY_DELAY = "delay_s";
constexpr const char* KEY_DURATION = "duration_s";
constexpr const char* KEY_SPEED = "speed";
constexpr const char* KEY_CYCLES = "cycles";

}  // namespace

SpinSettings SpinSettings::defaults() {
  return {config::DEFAULT_SPIN_DELAY_S, config::DEFAULT_SPIN_DURATION_S,
          config::DEFAULT_SPIN_SPEED, config::DEFAULT_SPIN_CYCLES};
}

SpinSettings SpinSettings::sanitized() const {
  SpinSettings s = *this;
  s.delaySeconds = constrain(s.delaySeconds, 0u, config::MAX_SPIN_DELAY_S);
  s.durationSeconds = constrain(s.durationSeconds, 1u, config::MAX_SPIN_DURATION_S);
  s.speed = constrain(s.speed, (int16_t)-config::MAX_SPEED, config::MAX_SPEED);
  s.cycles = constrain(s.cycles, (uint16_t)0, config::MAX_SPIN_CYCLES);
  return s;
}

namespace settings {

SpinSettings load() {
  const SpinSettings d = SpinSettings::defaults();
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/true)) {
    // Namespace doesn't exist yet (first boot).
    return d;
  }
  SpinSettings s;
  s.delaySeconds = prefs.getULong(KEY_DELAY, d.delaySeconds);
  s.durationSeconds = prefs.getULong(KEY_DURATION, d.durationSeconds);
  s.speed = prefs.getShort(KEY_SPEED, d.speed);
  s.cycles = prefs.getUShort(KEY_CYCLES, d.cycles);
  prefs.end();
  return s.sanitized();
}

bool save(const SpinSettings& s) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, /*readOnly=*/false)) return false;
  bool ok = prefs.putULong(KEY_DELAY, s.delaySeconds) > 0;
  ok &= prefs.putULong(KEY_DURATION, s.durationSeconds) > 0;
  ok &= prefs.putShort(KEY_SPEED, s.speed) > 0;
  ok &= prefs.putUShort(KEY_CYCLES, s.cycles) > 0;
  prefs.end();
  return ok;
}

}  // namespace settings
