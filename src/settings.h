#pragma once

#include <Arduino.h>

// Parameters of the automatic spin program, persisted in NVS.
struct SpinSettings {
  uint32_t delaySeconds;     // wait before each spin
  uint32_t durationSeconds;  // length of each spin (ramp-up included)
  int16_t speed;             // target speed while spinning
  uint16_t cycles;           // number of wait+spin cycles, 0 = forever

  static SpinSettings defaults();

  // Clamp every field into its valid range.
  SpinSettings sanitized() const;

  bool operator==(const SpinSettings& o) const {
    return delaySeconds == o.delaySeconds && durationSeconds == o.durationSeconds &&
           speed == o.speed && cycles == o.cycles;
  }
  bool operator!=(const SpinSettings& o) const { return !(*this == o); }
};

namespace settings {

// Load from NVS; falls back to defaults for anything missing.
SpinSettings load();

// Save to NVS. Returns false on failure.
bool save(const SpinSettings& s);

}  // namespace settings
