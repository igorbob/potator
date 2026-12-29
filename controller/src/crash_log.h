#pragma once

#include <stddef.h>
#include <stdint.h>

// What the controller was doing when it last crashed, kept in RTC memory that survives the
// reset (there is no USB while the platform spins, and the ESP-IDF core dump is never stored
// on this build: its writer crashes in the panic handler). The panic handler is wrapped
// (-Wl,--wrap=esp_panic_handler in platformio.ini) to record the crashing core, its program
// counter and a backtrace. For an interrupt watchdog that is the core that hung, where it hung.
// For a task watchdog it is only the watchdog's own interrupt: the breadcrumbs (main.cpp, and
// detail here) tell where the loop was. Decode the addresses with
//   xtensa-esp32s3-elf-addr2line -pfiaC -e .pio/build/esp32s3/firmware.elf <addresses>
// using the ELF of the firmware that crashed (/crash shows its sha256).
namespace crash_log {

constexpr size_t MAX_DEPTH = 12;

struct Record {
  uint32_t magic;
  uint32_t core;
  uint32_t exception;  // panic_exception_t: 0 debug, 1 interrupt wdt, 2 task wdt, 3 abort, 4 fault
  uint32_t pc;
  uint32_t depth;
  uint32_t bt[MAX_DEPTH];
  uint32_t detail;     // see setDetail, at the time of the crash
  char task[16];
};

// Fine-grained breadcrumb within a stage (e.g. which call while reading a hoverboard): kept
// in RTC memory, reported with the crash.
void setDetail(uint32_t d);
uint32_t detail();

// Call once at start-up: takes the record of the crash before (if there was one) and clears
// it. valid() tells if there was one.
void begin();
bool valid();
const Record& last();
// Human-readable: "core 1, interrupt watchdog, task async_tcp, pc 0x..., backtrace 0x... ".
void format(char* out, size_t len);

}  // namespace crash_log
