# Rotato

A rotating platform driven by two hoverboard mainboards. An ESP32-S3 reads the platform angle
from an AS5600 magnetic sensor and drives the hoverboards in closed loop, so the platform can turn
at a set speed or go to a set angle. A web UI controls it and shows live data for tuning.

| Folder | What | Runs on |
|---|---|---|
| [controller/](controller/) | Rotato controller: sensor, control loop, web UI | ESP32-S3 SuperMini |
| [hoverboard-firmware/](hoverboard-firmware/) | [hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC), configured for Rotato | each hoverboard mainboard (STM32F103) |

Open [rotato.code-workspace](rotato.code-workspace) in VS Code so PlatformIO picks up both projects.
Older versions (the Arduino sketch, the single-file PlatformIO build) are in the git history.

## Hardware

| Function            | ESP32 GPIO |
|---------------------|------|
| Hoverboard 1 TX / RX | 9 / 10 |
| Hoverboard 1 LED    | 11   |
| Hoverboard 2 TX / RX | 6 / 5 |
| Hoverboard 2 LED    | 4    |
| AS5600 SDA / SCL    | 13 / 12 |
| Status RGB (WS2812) | `RGB_BUILTIN` |

Each hoverboard is connected through the **right** sensor-board cable of its mainboard (USART3):
GND, TX and RX only. Never connect the red 15 V wire.

The magnet is assumed to sit on the platform axis (`SENSOR_REVS_PER_PLATFORM_REV = 1`), which makes
the angle absolute: it is still right after a reboot.

## Controller

Requires [PlatformIO](https://platformio.org/). From `controller/`:

```sh
cp include/secrets.example.h include/secrets.h   # then fill in Wi-Fi credentials
pio run -t upload        # firmware
pio run -t uploadfs      # web UI (data/) -> LittleFS
pio device monitor
```

After the first USB flash, both firmware and filesystem can be updated over the air at
`http://<device>/update` (`.pio/build/esp32s3/firmware.bin` / `littlefs.bin`, from `pio run` and
`pio run -t buildfs`). The motors are released when an OTA update starts.

On boot the device joins the network from `secrets.h`; if that fails within 10 s it starts its own
access point at `192.168.1.104`. It is also reachable as `http://rotato.local`.

### How it controls the platform

```
AS5600 ──► angle, unwrapped over turns ──► speed estimate (tracking observer)
                                                     │
 angle mode: target angle ─► accel/cruise/brake profile ─┐
 speed mode: target speed ─► ramp at accel ──────────────┴─► speed setpoint
                                                     │
             torque = ks + kv·vref + kp·e + ki·∫e − kd·dv/dt   (e = setpoint − measured)
                                                     │
                                 both hoverboards (torque mode, 200 Hz)
```

Modes, chosen in the web UI:

- **Speed**: hold a speed in deg/s. Changes ramp at *accel*.
- **Angle**: go to an angle (shortest way, or forced + / −), or move by a relative amount. Once
  within *tolerance* the motors let go. They push back if the platform is moved more than twice
  the tolerance away.
- **Torque**: open loop, no sensor involved. For commissioning.
- **Program**: wait *delay*, spin at *speed* for *duration*, repeat *cycles* times (0 = forever).
  Optionally starts after power-on (off by default).
- **STOP** brakes to standstill at *brake decel*, then releases. **release** cuts the torque at once
  (the platform coasts).

Safety: speed and torque mode stop if the web page loses contact for 5 s. In every mode the motors
are cut, with a message in the UI, when any of these happen:
- the sensor gives no reading for 100 ms
- the speed goes above *trip speed*
- the platform speeds up against the applied torque (sensor direction wrong, or someone pushing)

Also:
- With no hoverboard connected, every mode pauses (zero torque, shown as *PAUSED* in the UI). When a
  board comes back, the platform ramps up again from its actual speed instead of jumping.
- Each hoverboard cuts its own motors when it hears no command for 0.8 s, and the controller
  reboots if its main loop hangs for 5 s. The Status card shows why it last restarted.
- Values that are not finite numbers (NaN, infinity) are refused, both from the web UI and from
  flash. While an OTA update runs, only stop and release are accepted.
- If sensor reads keep failing, the I2C bus is restarted (at most once a second).

Tuning values, the program and the zero angle are saved in flash. Compile-time settings (pins, hard
limits, sensor direction, timings) are in [controller/include/config.h](controller/include/config.h).

### Commissioning and tuning

1. **Links**: the Status card shows each hoverboard as connected, with the baud rate it was found at
   (115200 and 460800 are tried automatically), and the angle sensor with `magnet ok`.
2. **Direction**: in the **Torque** tab, give a small positive torque. The speed must become
   **positive**. If it goes negative, set `SENSOR_INVERT = true` in config.h and re-flash.
   (Without this, closed-loop modes stop themselves with a direction fault.)
3. **Friction**: still in Torque, find the smallest torque that gets the platform moving: start
   *ks* a bit below that. Note the torque needed to hold a steady speed: *kv* ≈ that torque ÷ speed.
   *torque max* must be comfortably above both.
4. **Speed loop**: in the **Speed** tab, step between speeds and watch the Live chart. Raise *kp*
   until it follows the setpoint briskly without ringing. Then raise *ki* until the steady error
   disappears. Use *kd* only if needed. If the measured speed is noisy, lower *bandwidth*. If it
   lags, raise it. **pause** and **CSV** freeze or export the last 20 s.
5. **Angle**: in the **Angle** tab, use the ±1°/±10°/±90° buttons. *accel* and *max speed* shape the
   move. *angle kp* sets how firmly it homes in at the end. If it hunts around the target, lower
   *angle kp* or raise *tolerance*.
6. **Zero**: turn the platform to the position that should be 0° and press *Make the current angle 0°*.

### Code layout

| File | Responsibility |
|------|----------------|
| [main.cpp](controller/src/main.cpp) | setup/loop, 200 Hz control step, wires the modules together |
| [angle_sensor.*](controller/src/angle_sensor.h) | AS5600 over I2C, magnet health, bus recovery |
| [position_tracker.*](controller/src/position_tracker.h) | multi-turn position, glitch filter, speed observer (pure logic) |
| [hoverboard.*](controller/src/hoverboard.h) | UART link to one hoverboard, baud-rate detection |
| [hoverboard_protocol.*](controller/src/hoverboard_protocol.h) | command/feedback frames and parser (pure logic) |
| [control.*](controller/src/control.h) | speed loop (PID + feedforward), ramps, angle profile (pure math) |
| [motion.*](controller/src/motion.h) | modes, spin program, watchdog, faults → torque (pure logic) |
| [settings.*](controller/src/settings.h) | tuning, program, zero offset, validation (pure logic) |
| [settings_nvs.cpp](controller/src/settings_nvs.cpp) | settings persistence in NVS |
| [util.h](controller/src/util.h) | clamp and angle-wrap helpers |
| [commands.*](controller/src/commands.h) | queue from the web task to the main loop |
| [net.*](controller/src/net.h) | Wi-Fi station with access-point fallback, mDNS |
| [web.*](controller/src/web.h) | static web UI, WebSocket protocol (documented in web.h), OTA |
| [status_led.*](controller/src/status_led.h) | link LEDs and RGB status LED |
| [data/](controller/data/) | web UI |
| [boards/](controller/boards/) | PlatformIO board definition for the ESP32-S3 SuperMini |
| [test/](controller/test/) | unit tests and a closed-loop simulation, run on the computer |

Web requests arrive on the async TCP task. They are turned into `Command`s and queued, so all
motion state is only touched from `loop()`.

### Tests

The modules marked *pure logic* don't touch hardware, so they are tested on the computer (needs
gcc or clang). From `controller/`:

```sh
pio test -e native
```

`test_motion` also drives the real control code against a simulated platform (inertia, friction,
the hoverboard's command smoothing, 12-bit sensor) for speed holding, angle moves, stopping, a
wrong sensor direction and a lost hoverboard link. The simulated platform is not tuned to the real
one: the tests check behaviour (no overshoot, no wind-up, faults trip), not your gains.

## Hoverboard firmware

Upstream hoverboard-firmware-hack-FOC with these settings in
[Inc/config.h](hoverboard-firmware/Inc/config.h):

| Setting | Value | Why |
|---|---|---|
| variant | `VARIANT_USART` | controlled over serial |
| input / feedback | `CONTROL_SERIAL_USART3`, `FEEDBACK_SERIAL_USART3` | right sensor-board cable |
| `USART3_BAUD` | 115200 | the controller also accepts 460800 |
| `TANK_STEERING` | on | each command value drives one wheel, no mixing |
| `CTRL_MOD_REQ` | `TRQ_MODE` | the controller closes the speed/angle loop itself |
| battery beeps / power-off | off | |

The board itself smooths incoming commands (`DEFAULT_RATE`, `DEFAULT_FILTER`: about 50 ms). That
delay is part of what the speed loop has to cope with.

Flash each mainboard with an ST-Link (wiring and details: upstream project wiki). From
`hoverboard-firmware/`:

```sh
pio run -e VARIANT_USART -t upload
```
