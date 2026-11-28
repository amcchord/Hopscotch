// Hopscotch Core2 bridge: USB serial <-> BLE central for the Hopscotch robot.
// See controller/README.md and docs/LINK_PROTOCOL.md.
//
// Tasks:
//   NimBLE host (core 0, NimBLE's priority)  notifications -> notify queue
//   "ble"       (core 0, prio 2)             scan / connect / reconnect / NVS
//   "serial"    (core 1, prio 3)             USB packets both ways, status polling
//   Arduino loop (core 1, prio 1)            touch, buttons, STOP, display
#include "third_party.h"

#include <cstdarg>

#include "ble_central.h"
#include "serial_link.h"
#include "ui.h"

namespace {
// UART0 carries the binary packet stream, so no component may print to it.
int discardLog(const char*, va_list) { return 0; }
}  // namespace

void setup() {
    esp_log_set_vprintf(discardLog);
    esp_log_level_set("*", ESP_LOG_NONE);
    serial_link::begin();

    M5.Log.setLogLevel(m5::log_target_serial, ESP_LOG_NONE);
    auto cfg = M5.config();
    cfg.serial_baudrate = 0;   // Serial is ours (921600, custom buffers)
    cfg.internal_imu = false;
    cfg.internal_rtc = false;
    cfg.internal_mic = false;
    cfg.internal_spk = false;
    M5.begin(cfg);

    ui::begin();
    ble_central::begin();
    serial_link::start();
}

void loop() {
    ui::tick();
    delay(10);   // ~100 Hz input scan; STOP latency is dominated by this
}
