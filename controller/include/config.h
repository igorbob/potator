#pragma once

#include <stdint.h>

#ifdef ARDUINO
#include <Arduino.h>  // RGB_BUILTIN
#endif

// Compile-time configuration. Everything that is tuned while the platform runs (PID gains,
// speed/acceleration limits, spin program) lives in settings.h and is changed from the web UI.
// Credentials live in secrets.h (not committed).

namespace config {

// ---------------------------------------------------------------- pins
// Hoverboard 1 -> Serial1, hoverboard 2 -> Serial2. Each connects to the LEFT sensor-board
// cable of its mainboard (USART2 in hoverboard-firmware/). Never connect the red 15 V wire.
constexpr int HB1_TX  = 9;
constexpr int HB1_RX  = 10;
constexpr int HB1_LED = 11;

constexpr int HB2_TX  = 6;
constexpr int HB2_RX  = 5;
constexpr int HB2_LED = 4;

// AS5600 magnetic angle sensor (I2C).
constexpr int SENSOR_SDA = 13;
constexpr int SENSOR_SCL = 12;
constexpr uint32_t SENSOR_I2C_HZ = 400000;

#ifdef ARDUINO
// On-board WS2812.
constexpr int STATUS_RGB_PIN = RGB_BUILTIN;
#endif

// ---------------------------------------------------------------- serial
constexpr uint32_t DEBUG_BAUD = 115200;

// Hoverboard UART baud rates, tried in this order until valid feedback frames arrive.
// hoverboard-firmware/ is built with 115200 (USART2_BAUD); an earlier build used 460800.
constexpr uint32_t HOVER_BAUDS[] = {115200, 460800};
constexpr uint32_t HOVER_BAUD_PROBE_MS  = 400;  // listen this long before trying the next rate
constexpr uint32_t HOVER_LINK_TIMEOUT_MS = 500; // no valid feedback for this long = disconnected

// ---------------------------------------------------------------- control loop
// Sensor read + controller update + command to the hoverboards. 200 Hz matches the main
// loop of the hoverboard firmware (5 ms), so sending faster gains nothing.
constexpr uint32_t CONTROL_PERIOD_US = 5000;
// After a stall of the main loop, the controller is stepped with at most this time step, so
// one late step cannot make the speed observer or the integrator jump.
constexpr uint32_t CONTROL_MAX_STEP_US = 4 * CONTROL_PERIOD_US;

// Hard limits. Tuning values from the web UI are clamped to these.
constexpr int16_t TORQUE_LIMIT     = 400;   // hoverboard command units (firmware range +-1000)
constexpr float   SPEED_LIMIT_DPS  = 180.0f; // platform deg/s
constexpr float   ACCEL_LIMIT_DPS2 = 360.0f; // platform deg/s^2

// ---------------------------------------------------------------- angle sensor
// How many turns the magnet makes per platform turn. 1 = magnet on the platform axis, so the
// angle is absolute and survives a reboot. Anything else only gives a relative angle.
constexpr float SENSOR_REVS_PER_PLATFORM_REV = 1.0f;

// Positive torque must make the measured angle increase. If it doesn't (check in torque mode:
// a positive torque should show a positive speed), flip this.
constexpr bool SENSOR_INVERT = false;

// Samples that jump more than this many raw ticks (of 4096) from the previous one are treated
// as read glitches and dropped. At 200 Hz, 400 ticks/sample is ~20 sensor turns per second.
constexpr uint16_t SENSOR_MAX_STEP_TICKS = 400;
// After this many dropped samples in a row, accept the reading anyway (resynchronise).
constexpr uint8_t  SENSOR_MAX_GLITCHES_IN_A_ROW = 4;
// No good reading for this long = sensor fault: closed-loop modes cut the motors.
constexpr uint32_t SENSOR_FAULT_MS = 100;
// After this many failed reads in a row, the I2C driver is restarted (at most once a second).
// That clears a bus left hanging by a disturbed transfer.
constexpr uint16_t SENSOR_BUS_RESET_ERRORS = 40;
// How often to read the magnet status register.
constexpr uint32_t SENSOR_STATUS_INTERVAL_MS = 250;
// Upper bound for the velocity estimator bandwidth (stability at CONTROL_PERIOD_US).
constexpr float    SENSOR_MAX_BANDWIDTH_HZ = 20.0f;

// ---------------------------------------------------------------- wheel odometry
// The hoverboards count hall edges per wheel (extended feedback, hoverboard-firmware/). That
// gives four independent measures of how far the platform turned, next to the angle sensor.
// They catch the magnet belt slipping, single wheels slipping and a blocked platform, and
// take over when the sensor fails. See odometry.h.

// Geometry: the ratio between wheel counts and platform degrees is learned per wheel while the
// platform turns on the angle sensor. Until then (e.g. no sensor fitted) the wheels run at the
// ratio from this geometry, so the angle is only as exact as these numbers: measure the rolling
// diameter for better than ~2 %.
constexpr float WHEEL_DIAMETER_M     = 0.165f;  // 6.5"
constexpr float WHEEL_TRACK_RADIUS_M = 0.285f;  // pivot to wheel contact (wheel centres 57 cm apart)
// Which way each wheel's counter runs when the platform turns the positive way, for that
// geometric ratio (learned ratios carry their own sign). Order: HB1 left, HB1 right, HB2 left,
// HB2 right. +1: the controller sends cmd1 = +torque, cmd2 = -torque, which the firmware
// (TANK_STEERING) passes on as +torque to both motors, so every counter counts up under
// positive torque, and positive torque is the positive direction (see SENSOR_INVERT).
// Wrong signs show as a direction fault in closed loop, or wheels slipping all the time.
constexpr int8_t WHEEL_COUNT_SIGN[4] = {1, 1, 1, 1};
// A learned ratio more than this factor away from the geometric one is rejected.
constexpr float ODO_RATIO_TOLERANCE = 1.5f;

// Learning: the sensor and each wheel are compared over windows of this much platform travel.
constexpr float ODO_LEARN_WINDOW_DEG = 15.0f;
// The ratio averages over about this much travel (older windows fade out).
constexpr float ODO_LEARN_MEMORY_DEG = 1080.0f;
// A wheel is used once it has been learned over this much travel.
constexpr float ODO_CALIBRATED_DEG = 180.0f;
// This many learning windows or slips in a row that disagree with a calibrated wheel: learn it
// anew (a board or motor was swapped, or the stored ratio is wrong).
constexpr uint8_t ODO_RELEARN_WINDOWS = 8;

// Disagreement (deg) between a wheel, or the sensor, and the rest that counts as a slip.
// One hall count is ~1.2 deg of platform, so this must stay well above that.
constexpr float ODO_SLIP_DEG = 3.0f;
// Wheels within this of each other agree.
constexpr float ODO_AGREE_DEG = 2.0f;
// For ODO_TRAVEL_WINDOW_DEG of travel after a belt slip, a disagreement above this is
// corrected as well (the belt may still be creeping). Creep corrections adding up to
// ODO_SLIP_DEG count as another slip.
constexpr float ODO_CREEP_DEG = 2.0f;
// Disagreements are measured over about this much recent travel; slower drift (scrubbing
// tyres, a slightly-off ratio) is forgiven. Creep of the magnet belt slower than about
// ODO_SLIP_DEG per this much travel can not be told from that.
constexpr float ODO_TRAVEL_WINDOW_DEG = 90.0f;

// The sensor slipping this many times within ODO_SLIP_STORM_MS: stop trusting it and run on
// the wheels (heading marked uncertain).
constexpr uint8_t  ODO_SLIP_STORM_COUNT = 3;
constexpr uint32_t ODO_SLIP_STORM_MS    = 10000;
// Back to the sensor after it has agreed with the wheels for this long and this much travel.
constexpr uint32_t ODO_SENSOR_TRUST_MS  = 10000;
constexpr float    ODO_SENSOR_TRUST_DEG = 30.0f;
// At least this many working wheels to run on wheels alone.
constexpr uint8_t ODO_MIN_WHEELS = 2;
// Wheel counts older than this are not used (the board stopped sending).
constexpr uint32_t ODO_WHEEL_MAX_AGE_MS = 100;
// Upper bound for the wheel speed estimator bandwidth (wheel counts are coarse: ~1.2 deg).
constexpr float ODO_MAX_BANDWIDTH_HZ = 3.0f;
// The same while all wheels in use are timed (boards that send edge times: HallTiming).
constexpr float ODO_MAX_BANDWIDTH_TIMED_HZ = 6.0f;

// Blocked: over the last ODO_BLOCKED_WINDOW_DEG of wheel travel, the wheels turned
// ODO_BLOCKED_DEG while the sensor followed less than ODO_STUCK_SHARE of that (after 7-8 deg
// of wheel travel). The platform is stuck and the wheels spin, or the magnet belt slips
// (almost) completely; either way the motors are cut. While the wheels are faster than
// ODO_STUCK_MIN_DPS and the sensor slower than ODO_STUCK_SHARE of that, no slip is decided.
constexpr float ODO_BLOCKED_WINDOW_DEG = 6.0f;
constexpr float ODO_BLOCKED_DEG        = 4.0f;
constexpr float ODO_STUCK_SHARE        = 0.25f;
constexpr float ODO_STUCK_MIN_DPS      = 2.0f;

// Learned wheel ratios are saved to flash at most this often (and only when they changed).
constexpr uint32_t ODO_SAVE_INTERVAL_MS = 10UL * 60UL * 1000UL;
constexpr float    ODO_SAVE_CHANGE      = 0.005f;  // relative change worth saving

// ---------------------------------------------------------------- motion
// A stop is finished (motors released) once the platform is slower than this for STOP_SETTLE_MS.
constexpr float    STOPPED_DPS    = 0.5f;
constexpr uint32_t STOP_SETTLE_MS = 500;

// Runaway check: torque is applied one way but the platform speeds up the other way by more
// than RUNAWAY_SPEEDUP_DPS (counted from RUNAWAY_MIN_DPS), with the torque opposing the motion
// for at least RUNAWAY_HOLD_MS, or by more than RUNAWAY_FAST_SPEEDUP_DPS at all. That only happens when the sensor counts the wrong way round,
// or someone pushes the platform. Cuts the motors. The hold time keeps a speed loop that
// oscillates (seen on the wheels without the angle sensor, ~2 Hz: the torque reverses for up
// to half a period while the measured speed, lagging, still rises) from tripping it.
constexpr float    RUNAWAY_MIN_DPS     = 3.0f;
constexpr float    RUNAWAY_SPEEDUP_DPS = 5.0f;
constexpr uint32_t RUNAWAY_HOLD_MS     = 500;
constexpr float    RUNAWAY_FAST_SPEEDUP_DPS = 15.0f;

// Angle mode: "at target" once within tuning pos_tolerance and slower than this.
constexpr float AT_TARGET_DPS = 1.0f;

// Speed and torque mode are stopped when no web client has been heard from for this long
// (dead-man switch). 0 disables. Angle moves and the spin program are not affected.
constexpr uint32_t MANUAL_WATCHDOG_MS = 5000;

// When no hoverboard is connected, every mode pauses: zero torque, no integrator wind-up.
// When a board comes back, the speed setpoint restarts from the measured speed and ramps
// from there, so the platform does not jump. (Each board also cuts its own motors when it
// hears no command for 0.3 s: SERIAL_TIMEOUT in hoverboard-firmware/.)

// The main loop is watched by the ESP32 task watchdog: if loop() does not return within 5 s
// (CONFIG_ESP_TASK_WDT_TIMEOUT_S), the controller reboots. The hoverboards stop on their own
// serial timeout in the meantime.

// ---------------------------------------------------------------- spin program defaults
// Used on first boot or when stored settings are missing/invalid.
constexpr uint32_t DEFAULT_SPIN_DELAY_S    = 120;
constexpr uint32_t DEFAULT_SPIN_DURATION_S = 8 * 3600;
constexpr float    DEFAULT_SPIN_SPEED_DPS  = 10.0f;
constexpr uint16_t DEFAULT_SPIN_CYCLES     = 1;     // 0 = repeat forever
constexpr bool     DEFAULT_AUTOSTART       = false; // run the program after power-on

constexpr uint32_t MAX_SPIN_DELAY_S    = 7 * 24 * 3600;
constexpr uint32_t MAX_SPIN_DURATION_S = 7 * 24 * 3600;
constexpr uint16_t MAX_SPIN_CYCLES     = 10000;

// Settings changed from the web UI are written to flash this long after the last change,
// so dragging a slider doesn't wear out the flash.
constexpr uint32_t SETTINGS_SAVE_DELAY_MS = 2000;

// ---------------------------------------------------------------- network
constexpr const char* HOSTNAME = "rotato";            // also mDNS: http://rotato.local
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;   // then fall back to access point
constexpr uint8_t AP_IP[4]      = {192, 168, 1, 104};
constexpr uint8_t AP_NETMASK[4] = {255, 255, 255, 0};

constexpr uint32_t STATUS_BROADCAST_INTERVAL_MS = 500; // mode, boards, sensor health
constexpr uint32_t TELEMETRY_INTERVAL_MS        = 50;  // angle/speed/torque for the live chart

}  // namespace config
