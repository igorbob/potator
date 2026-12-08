#include "commands.h"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

namespace {
QueueHandle_t queue = nullptr;
constexpr UBaseType_t QUEUE_LENGTH = 32;
}  // namespace

namespace commands {

void begin() { queue = xQueueCreate(QUEUE_LENGTH, sizeof(Command)); }

bool push(const Command& cmd) {
  if (!queue) return false;
  // Emergency stop must never be dropped: make room if needed.
  if (cmd.type == Command::Type::EmergencyStop && uxQueueSpacesAvailable(queue) == 0) {
    xQueueReset(queue);
  }
  return xQueueSend(queue, &cmd, 0) == pdTRUE;
}

bool pop(Command& cmd) { return queue && xQueueReceive(queue, &cmd, 0) == pdTRUE; }

}  // namespace commands
