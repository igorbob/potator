# Rotato

A rotating platform driven by two hoverboard mainboards, controlled by an ESP32-S3.
The ESP32 runs a timed spin program (or manual control) and serves a web UI for control and telemetry.

The previous Arduino IDE sketch is kept in [arduino-implementation/](arduino-implementation/) for reference.

## Hardware

| Function            | GPIO |
|---------------------|------|
| Hoverboard 1 TX     | 9    |
| Hoverboard 1 RX     | 10   |
| Hoverboard 1 LED    | 11   |
| Hoverboard 2 TX     | 6    |
| Hoverboard 2 RX     | 5    |
| Hoverboard 2 LED    | 4    |
| Status RGB (WS2812) | 48 (`RGB_BUILTIN`) |

Both hoverboards use 115200 baud UART with the `0xABCD` start-frame protocol. Each board gets
`motor1 = speed, motor2 = -speed`.

## Building

Requires [PlatformIO](https://platformio.org/) (CLI or the VS Code extension).

```sh
cp include/secrets.example.h include/secrets.h   # then fill in Wi-Fi credentials
pio run -t upload        # firmware
pio run -t uploadfs      # web UI (data/) -> LittleFS
pio device monitor
```

After the first USB flash, both firmware and filesystem can be updated over the air at
`http://<device>/update`. Build them with `pio run` and `pio run -t buildfs`, then upload
`.pio/build/esp32s3/firmware.bin` or `littlefs.bin`. Motors are stopped when an OTA update starts.

## Network

On boot the device joins the network from `secrets.h`. If that fails within 10 s, it starts its own
access point (`AP_SSID`) at `192.168.1.104`. It is also reachable as `http://rotato.local` (mDNS).

## Behaviour

- **Automatic** (default at boot): wait *delay* → spin at *speed* for *duration* → repeat for
  *cycles* (0 = forever) → stop. Settings are changed from the web UI and saved in NVS.
- **Manual**: speed follows the slider. If no web client is heard from for 5 s, the platform
  ramps to a stop.
- **Stop button**: emergency stop. Commands 0 immediately (no ramp) and switches to manual.
- All other speed changes ramp at 50 units/s.

Tunables (timings, ramp rate, speed limits, defaults) are in [include/config.h](include/config.h).

## Code layout

| File | Responsibility |
|------|----------------|
| [src/main.cpp](src/main.cpp) | setup/loop, wires the modules together |
| [src/hoverboard.*](src/hoverboard.h) | UART protocol for one hoverboard |
| [src/motion.*](src/motion.h) | auto program, manual mode, ramping (pure logic) |
| [src/settings.*](src/settings.h) | spin program settings, NVS persistence |
| [src/commands.*](src/commands.h) | queue from the web task to the main loop |
| [src/net.*](src/net.h) | Wi-Fi station with access-point fallback, mDNS |
| [src/web.*](src/web.h) | static web UI, WebSocket protocol, OTA |
| [src/status_led.*](src/status_led.h) | link LEDs and RGB status LED |
| [data/](data/) | web UI |

Web requests arrive on the async TCP task. They are turned into `Command`s and queued, so all
motion state is only touched from `loop()`.
