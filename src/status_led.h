#pragma once

#include <Arduino.h>

// Per-hoverboard link LEDs plus the on-board RGB LED.
//
// RGB colours:
//   blue   booting
//   cyan   all hoverboards connected
//   amber  some hoverboards connected
//   dim green  no hoverboard connected
//   red    emergency stop / manual mode at standstill after a stop
namespace status_led {

enum class Rgb : uint8_t { Booting, AllConnected, SomeConnected, NoneConnected, Stopped };

void begin(const int* linkPins, size_t count);
void setLink(size_t index, bool connected);
void setRgb(Rgb state);

}  // namespace status_led
