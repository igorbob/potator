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
// Hoverboard 1 -> Serial1, hoverboard 2 -> Serial2. Each connects to the RIGHT sensor-board
// cable of its mainboard (USART3 in hoverboard-firmware/). Never connect the red 15 V wire.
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
// hoverboard-firmware/ is built with 115200 (USART3_BAUD); an earlier build used 460800.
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

// ---------------------------------------------------------------- motion
// Below this speed the static-friction feedforward (tuning ks) is scaled down linearly,
// so it does not chatter around standstill.
constexpr float KS_BLEND_DPS = 1.0f;

// A stop is finished (motors released) once the platform is slower than this for STOP_SETTLE_MS.
constexpr float    STOPPED_DPS    = 0.5f;
constexpr uint32_t STOP_SETTLE_MS = 500;

// Runaway check: torque is applied one way but the platform speeds up the other way by more
// than RUNAWAY_SPEEDUP_DPS (counted from RUNAWAY_MIN_DPS). That only happens when the sensor
// counts the wrong way round, or someone pushes the platform. Cuts the motors.
constexpr float RUNAWAY_MIN_DPS     = 3.0f;
constexpr float RUNAWAY_SPEEDUP_DPS = 5.0f;

// Angle mode: "at target" once within tuning pos_tolerance and slower than this.
constexpr float AT_TARGET_DPS = 1.0f;

// Speed and torque mode are stopped when no web client has been heard from for this long
// (dead-man switch). 0 disables. Angle moves and the spin program are not affected.
constexpr uint32_t MANUAL_WATCHDOG_MS = 5000;

// When no hoverboard is connected, every mode pauses: zero torque, no integrator wind-up.
// When a board comes back, the speed setpoint restarts from the measured speed and ramps
// from there, so the platform does not jump. (Each board also cuts its own motors when it
// hears no command for 0.8 s: SERIAL_TIMEOUT in hoverboard-firmware/.)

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
