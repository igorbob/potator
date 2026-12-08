#include "status_led.h"

#include "config.h"

namespace status_led {

namespace {
constexpr size_t MAX_LINKS = 4;
int pins[MAX_LINKS];
int8_t linkState[MAX_LINKS];  // -1 unknown, 0 off, 1 on
size_t numLinks = 0;
int rgbState = -1;
}  // namespace

void begin(const int* linkPins, size_t count) {
  numLinks = min(count, MAX_LINKS);
  for (size_t i = 0; i < numLinks; i++) {
    pins[i] = linkPins[i];
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
    linkState[i] = 0;
  }
  setRgb(Rgb::Booting);
}

void setLink(size_t index, bool connected) {
  if (index >= numLinks || linkState[index] == (int8_t)connected) return;
  linkState[index] = connected;
  digitalWrite(pins[index], connected ? HIGH : LOW);
}

void setRgb(Rgb state) {
  // Only write on change: each write is an RMT transaction.
  if (rgbState == (int)state) return;
  rgbState = (int)state;
  switch (state) {
    case Rgb::Booting:       neopixelWrite(config::STATUS_RGB_PIN, 0, 0, 50); break;
    case Rgb::AllConnected:  neopixelWrite(config::STATUS_RGB_PIN, 0, 50, 50); break;
    case Rgb::SomeConnected: neopixelWrite(config::STATUS_RGB_PIN, 50, 20, 0); break;
    case Rgb::NoneConnected: neopixelWrite(config::STATUS_RGB_PIN, 0, 10, 0); break;
    case Rgb::Stopped:       neopixelWrite(config::STATUS_RGB_PIN, 50, 0, 0); break;
  }
}

}  // namespace status_led
