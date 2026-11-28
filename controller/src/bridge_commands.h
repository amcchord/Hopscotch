#pragma once
// CHAN_BRIDGE command handling: parses the JSON with ArduinoJson (fixed
// arena, no heap) and dispatches the interpreted command.
#include <cstddef>

namespace bridge_commands {

// Called from the serial task with a NUL-terminated JSON body.
void handle(const char* json, size_t len);

}  // namespace bridge_commands
