#include "crash_log.h"

#include <esp_attr.h>
#include <esp_private/panic_internal.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/xtensa_context.h>
#include <stdio.h>
#include <string.h>

#include "esp_debug_helpers.h"

namespace {
constexpr uint32_t MAGIC = 0x43525348;  // "CRSH"
RTC_NOINIT_ATTR crash_log::Record rtcRecord;
RTC_NOINIT_ATTR uint32_t rtcDetail;
crash_log::Record taken;
// Set by the first panic. The ESP-IDF core dump writer itself crashes on this build (which is
// why no core dump is ever stored), re-entering the panic handler: keep the first record.
DRAM_ATTR bool panicking = false;
bool haveTaken = false;

// Return address in a Xtensa windowed call: the top two bits hold the window increment.
inline uint32_t IRAM_ATTR codeAddress(uint32_t pc) {
  return (pc & 0x80000000u) ? ((pc & 0x3fffffffu) | 0x40000000u) - 3 : pc;
}

const char* exceptionName(uint32_t e) {
  switch (e) {
    case PANIC_EXCEPTION_DEBUG: return "debug exception";
    case PANIC_EXCEPTION_IWDT: return "interrupt watchdog";
    case PANIC_EXCEPTION_TWDT: return "task watchdog";
    case PANIC_EXCEPTION_ABORT: return "abort";
    case PANIC_EXCEPTION_FAULT: return "fault";
    default: return "panic";
  }
}
}  // namespace

extern "C" void __real_esp_panic_handler(panic_info_t* info);

// Runs in the panic handler: nothing that needs the flash cache or locks, and the record is
// complete (magic last but one) before anything that could fault in turn.
extern "C" void IRAM_ATTR __wrap_esp_panic_handler(panic_info_t* info) {
  if (panicking) {
    __real_esp_panic_handler(info);
    return;
  }
  panicking = true;
  crash_log::Record& r = rtcRecord;
  r.magic = 0;
  r.core = static_cast<uint32_t>(info->core);
  r.exception = static_cast<uint32_t>(info->exception);
  r.detail = rtcDetail;
  r.depth = 0;
  r.pc = 0;
  r.task[0] = '\0';
  const XtExcFrame* f = static_cast<const XtExcFrame*>(info->frame);
  if (f != nullptr) {
    r.pc = codeAddress(f->pc);
    esp_backtrace_frame_t fr = {f->pc, f->a1, f->a0, const_cast<XtExcFrame*>(f)};
    for (size_t i = 0; i < crash_log::MAX_DEPTH; i++) {
      if (!esp_backtrace_get_next_frame(&fr)) break;
      r.bt[r.depth++] = codeAddress(fr.pc);
      if (fr.next_pc == 0) break;
    }
  }
  r.magic = MAGIC;
  // The task on the crashing core (FreeRTOS runs from IRAM in this build).
  TaskHandle_t t = xTaskGetCurrentTaskHandleForCPU(info->core);
  const char* name = t ? pcTaskGetName(t) : nullptr;
  if (name != nullptr) {
    size_t i = 0;
    for (; i + 1 < sizeof(r.task) && name[i]; i++) r.task[i] = name[i];
    r.task[i] = '\0';
  }
  __real_esp_panic_handler(info);
}

namespace crash_log {

void setDetail(uint32_t d) { rtcDetail = d; }
uint32_t detail() { return rtcDetail; }

void begin() {
  haveTaken = rtcRecord.magic == MAGIC && rtcRecord.depth <= MAX_DEPTH;
  if (haveTaken) {
    taken = rtcRecord;
    taken.task[sizeof(taken.task) - 1] = '\0';
  }
  rtcRecord.magic = 0;
}

bool valid() { return haveTaken; }
const Record& last() { return taken; }

void format(char* out, size_t len) {
  if (!haveTaken) {
    snprintf(out, len, "none");
    return;
  }
  const Record& r = taken;
  int n = snprintf(out, len, "core %lu, %s, task %s, detail 0x%lx, pc 0x%08lx, backtrace",
                   (unsigned long)r.core, exceptionName(r.exception), r.task[0] ? r.task : "?",
                   (unsigned long)r.detail, (unsigned long)r.pc);
  for (uint32_t i = 0; i < r.depth && n > 0 && (size_t)n < len; i++) {
    n += snprintf(out + n, len - n, " 0x%08lx", (unsigned long)r.bt[i]);
  }
}

}  // namespace crash_log
