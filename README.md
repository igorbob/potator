# Rotato

A rotating platform driven by two hoverboard mainboards. An ESP32-S3 reads the platform angle
from an AS5600 magnetic sensor, checks it against the hall sensors of the four wheels, and drives
the hoverboards in closed loop, so the platform can turn at a set speed or go to a set angle. A web
UI controls it and shows live data for tuning.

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

Each hoverboard is connected through the **left** sensor-board cable of its mainboard (USART2):
GND, TX and RX only. Never connect the red 15 V wire.

The platform axis carries a slip ring, so the magnet sits on a rod next to it, driven 1:1 by a
belt (`SENSOR_REVS_PER_PLATFORM_REV = 1`). That makes the angle absolute: it is still right after a
reboot. The belt can slip, which the wheels catch (see below).

The wheels are 6.5" (16.5 cm), their centres 57 cm apart: 28.5 cm from the axis
(`WHEEL_DIAMETER_M`, `WHEEL_TRACK_RADIUS_M` in config.h). With 90 hall edges per wheel turn, that
is about 1.16° of platform per edge, ~310 per platform turn.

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
AS5600 ──► angle, unwrapped over turns ──┐
                                         ├─► position + speed (odometry, tracking observer)
4 wheels ──► hall edge counters ─────────┘           │
 angle mode: target angle ─► accel/cruise/brake profile ─┐
 speed mode: target speed ─► ramp at accel ──────────────┴─► speed setpoint
                                                     │
     torque = ks + kv·vref + ka·aref + kp·e + ki·∫e − kd·dv/dt   (e = setpoint − measured)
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
- no position: the sensor gives no reading for 100 ms and the wheels can't take over
- the speed goes above *trip speed*
- the platform speeds up against the applied torque (sensor direction wrong, or someone pushing):
  by 5 deg/s with the torque opposing it for 0.5 s, or by 15 deg/s at all. A speed loop that
  overshoots briefly, which happens on the lagging wheel-based speed, does not count
- the wheels turn but the platform doesn't (blocked, or the magnet belt slips completely)

Also:
- With no hoverboard connected, every mode pauses (zero torque, shown as *PAUSED* in the UI). When a
  board comes back, the platform ramps up again from its actual speed instead of jumping.
- Each hoverboard cuts its own motors when it hears no command for 0.3 s, and the controller
  reboots if its main loop hangs for 5 s. The Status card shows why it last restarted; after a
  watchdog reset also where the loop was and when. `http://<device>/crash` shows the backtrace of
  the last crash if the ESP-IDF stored a core dump (`/coredump` downloads it whole).
- Values that are not finite numbers (NaN, infinity) are refused, both from the web UI and from
  flash. While an OTA update runs, only stop and release are accepted.
- If sensor reads keep failing, the I2C bus is restarted (at most once a second).

Tuning values, the program and the zero angle are saved in flash. Compile-time settings (pins, hard
limits, sensor direction, timings) are in [controller/include/config.h](controller/include/config.h).

### Position: angle sensor and wheels

The angle sensor stays the reference: it is absolute and ten times finer than a hall edge. The
wheels are a second, independent opinion. Either can slip, so they vote
([odometry.h](controller/src/odometry.h)):

| What happens | What it does |
|---|---|
| one wheel disagrees with the rest | that wheel slipped: counted, ignored, re-synced |
| the sensor disagrees with most wheels | the magnet belt slipped: the zero is corrected by the difference, the motion carries on |
| the belt keeps slipping (3 times in 10 s) | runs on the wheels; back to the sensor once it agrees again for 10 s and 30° |
| the sensor fails | runs on the wheels; back to the sensor when it returns |
| no sensor at all | runs on the wheels, angles relative (see below) |
| the wheels turn, the sensor doesn't move | blocked: the motors are cut |

While it runs on the wheels the UI shows an amber banner. After a slipping belt, or more than a
quarter turn on the wheels, the heading may be a few degrees off: the banner then suggests setting
the zero again.

Each wheel's ratio (platform degrees per hall edge) is learned while the sensor is trusted: the
first half turn, then refined as it runs, and saved in flash. A wheel that keeps disagreeing is
learned again by itself (e.g. after a tyre change). Until a wheel is learned it is only used when
there is nothing better, at the nominal ratio from the wheel size. The **Position** box on the
Status card shows the source, belt slips and corrections, and per wheel its ratio, its present
deviation and its slip count. **Relearn wheel ratios** starts over.

Limits:
- The wheels compare with the sensor over the last 90° of travel, so a belt that creeps very
  slowly (less than 3° per 90°) is not noticed. Right after a slip it is watched more closely
  (2°), so a slip that drags on is corrected to within about 2°.
- All wheels slipping alike (braking too hard) looks like the belt slipping.
- It needs the extended feedback of the modified hoverboard firmware below. With upstream firmware
  everything works as before, on the sensor alone.

#### Without the angle sensor

The magnet is not required. Without it, every mode runs on the wheels:
- Angles are relative: 0° is where the platform was at power-on, or where you last pressed *Make
  the current angle 0°*. That zero lasts until the next power-on. The magnet's stored zero is left
  alone.
- Wheels that have never been learned use the nominal ratio from `WHEEL_DIAMETER_M` and
  `WHEEL_TRACK_RADIUS_M`. Speeds and angles are then a few percent off, as far as the real rolling
  diameter differs from 16.5 cm. Once the magnet has taught them, the learned ratios are used.
- Nothing notices a blocked platform or wheels slipping on the base. Wheels that slip on their
  own are still outvoted by the others.
- Speed comes from the wheels too. A hall edge is ~1.2° of platform, too coarse on its own for a
  steady slow speed. The boards therefore also send when each wheel's last edge happened, timed
  to 62.5 µs. From that, the controller works out where each wheel is between two edges
  ([hall_timing.h](controller/src/hall_timing.h)), and the speed estimate can be quicker (up
  to 6 Hz instead of 3 Hz). The Position box shows `wheel speed … (timed)` when all wheels in
  use are timed. Boards with older firmware still work, with the coarse speed.
- If the sensor turns up later, angles become absolute again. A target the platform is holding
  stays where it is on the platform.

Before closed loop, check the wheel direction in the **Torque** tab: a positive torque must give a
positive speed. If it doesn't, the counters run the other way from what `WHEEL_COUNT_SIGN` in
config.h assumes (all +1, from the firmware's motor mapping): closed loop would stop with a direction
fault. A single wheel the wrong way shows up as that wheel slipping all the time.

### Commissioning and tuning

1. **Links**: the Status card shows each hoverboard as connected, with the baud rate it was found at
   (115200 and 460800 are tried automatically), and the angle sensor with `magnet ok`.
2. **Direction**: in the **Torque** tab, give a small positive torque. The speed must become
   **positive**. If it goes negative, set `SENSOR_INVERT = true` in config.h and re-flash.
   (Without this, closed-loop modes stop themselves with a direction fault.)
3. **Friction**: still in Torque, find the smallest torque that gets the platform moving: start
   *ks* a bit below that. Note the torque needed to hold a steady speed: *kv* ≈ that torque ÷ speed.
   *torque max* must be comfortably above both. *ks fade-in* builds ks up over the first few deg/s
   of a move, so the start is soft instead of a kick; to the end of the move it stays on in full.
   *ka* adds torque for the planned acceleration (+ speeding up, − braking).
4. **Wheels**: the wheels learn while the platform turns, in any mode. After half a turn the
   Position box shows all four with a ratio (about ±1.16) and deviations of about a degree or less.
5. **Speed loop**: in the **Speed** tab, step between speeds and watch the Live chart. Raise *kp*
   until it follows the setpoint briskly without ringing. Then raise *ki* until the steady error
   disappears. Use *kd* only if needed. If the measured speed is noisy, lower *bandwidth*. If it
   lags, raise it. **pause** and **CSV** freeze or export the last 20 s.
   Tuned without the angle sensor (speed from the wheels, lagging more): kp 1.5, ki 1, kd 0, ks 18,
   ks fade-in 4, accel 15, tolerance 0.75 gave smooth moves; the defaults oscillate there.
6. **Angle**: in the **Angle** tab, use the ±1°/±10°/±90° buttons. *accel* and *max speed* shape the
   move. *angle kp* sets how firmly it homes in at the end. If it hunts around the target, lower
   *angle kp* or raise *tolerance*.
7. **Zero**: turn the platform to the position that should be 0° and press *Make the current angle 0°*.

### Code layout

| File | Responsibility |
|------|----------------|
| [main.cpp](controller/src/main.cpp) | setup/loop, 200 Hz control step, wires the modules together |
| [angle_sensor.*](controller/src/angle_sensor.h) | AS5600 over I2C, magnet health, bus recovery |
| [position_tracker.*](controller/src/position_tracker.h) | multi-turn position, glitch filter, speed observer (pure logic) |
| [odometry.*](controller/src/odometry.h) | sensor and wheels combined: slips, belt correction, fallback, blocked (pure logic) |
| [tracking_observer.h](controller/src/tracking_observer.h) | position/speed observer shared by the two above |
| [hoverboard.*](controller/src/hoverboard.h) | UART link to one hoverboard, baud-rate detection |
| [hoverboard_protocol.*](controller/src/hoverboard_protocol.h) | command/feedback frames and parser (pure logic) |
| [control.*](controller/src/control.h) | speed loop (PID + feedforward), ramps, angle profile (pure math) |
| [motion.*](controller/src/motion.h) | modes, spin program, watchdog, faults → torque (pure logic) |
| [settings.*](controller/src/settings.h) | tuning, program, zero offset, wheel ratios, validation (pure logic) |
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
wrong sensor direction, a lost hoverboard link, a failed sensor (on the wheels) and a blocked
platform. `test_odometry` runs the odometry against simulated wheels and sensor: belt slips
(sudden, gradual, at rest), wheel slips, sensor loss and return, blocking, ratio learning, sensor
noise and jittery frames. The simulated platform is not tuned to the real
one: the tests check behaviour (no overshoot, no wind-up, faults trip), not your gains.

## Hoverboard firmware

Upstream hoverboard-firmware-hack-FOC with these settings in
[Inc/config.h](hoverboard-firmware/Inc/config.h):

| Setting | Value | Why |
|---|---|---|
| variant | `VARIANT_USART` | controlled over serial |
| input / feedback | `CONTROL_SERIAL_USART2`, `FEEDBACK_SERIAL_USART2` | left sensor-board cable |
| `USART2_BAUD` | 115200 | the controller also accepts 460800 |
| `TANK_STEERING` | on | each command value drives one wheel, no mixing |
| `CTRL_MOD_REQ` | `TRQ_MODE` | the controller closes the speed/angle loop itself |
| battery beeps / power-off | off | powered from two 36 V supplies |
| `INACTIVITY_TIMEOUT` | 0 (never) | upstream powers off after ~16 h idle; the board then needs its button |
| `N_MOT_MAX` | 200 rpm | ~350 °/s of platform, 2× the controller's limit: a last line of defence |
| `SERIAL_TIMEOUT` | 60 (0.3 s) | motors cut sooner when the controller goes quiet (upstream 0.8 s) |
| `SERIAL_TIMEOUT_BEEP` | 0 | no beeping without the controller; the board LED blinks instead |
| `FEEDBACK_EXTENDED` | on | the extended feedback frame below |

Rotato changes in the code (all behind these settings, so the other variants build as upstream):
- [Src/bldc.c](hoverboard-firmware/Src/bldc.c): a hall-edge counter per wheel, counted in the
  16 kHz motor interrupt. Signed, so it counts back when the wheel turns back. A skipped or
  invalid hall state counts as a hall error. The interrupt also keeps a tick count (62.5 µs), and
  each wheel stores the tick of its last counted edge.
- [Src/main.c](hoverboard-firmware/Src/main.c): an extended feedback frame (start word `0xABCF`,
  34 bytes, every 10 ms) with:
  - the hall counters, and per wheel the time since its last edge and its hall position;
  - the board tick;
  - DC currents and motor error codes;
  - whether the motors are enabled, the serial timeout flag and the hall error count.

  At 115200 baud the frame uses 30% of the link. The board LED is steady while commands arrive and
  blinks without them.

The controller accepts all three frames, so the boards can be flashed one at a time:
- the upstream frame;
- the current one;
- the earlier extended frame (`0xABCE`, 28 bytes, without edge times).

The Status card shows `upstream firmware` or `hall edges not timed` for a board that still sends
an older frame. It shows `board clock … kHz` once it has measured a timed board's tick against its
own clock; it should read about 16.00. Motor errors (hall sensor cable, motor blocked) and hall
errors show there too.

The board itself smooths incoming commands (`DEFAULT_RATE`, `DEFAULT_FILTER`: about 50 ms). That
delay is part of what the speed loop has to cope with.

Flash each mainboard with an ST-Link (wiring and details: upstream project wiki). From
`hoverboard-firmware/`:

```sh
pio run -e VARIANT_USART -t upload
```
