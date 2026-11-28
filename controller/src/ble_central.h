#pragma once
// BLE central for the Hopscotch robot (NimBLE-Arduino 1.4.x).
//
// A dedicated "ble" task (core 0) owns scanning, connecting, discovery,
// subscription, reconnect backoff and NVS. Notifications are received by a
// NimBLE GAP event listener on the NimBLE host task and copied straight into
// runtime::notifyQueue. writeFrame() is callable from any task: it uses the
// published connection/attribute handles with NimBLE's thread-safe
// write-without-response call and never waits for the peer.
#include <cstddef>
#include <cstdint>

#include "ble_addr.h"
#include "bridge_logic.h"

namespace ble_central {

enum class WriteResult : uint8_t { Ok, NotConnected, TooLong, Busy, Failed };

enum class RequestKind : uint8_t { Scan, Connect, Disconnect, Auto, Reconnect };

struct Request {
    RequestKind kind = RequestKind::Scan;
    uint8_t seconds = 0;          // Scan
    bool has_addr = false;        // Connect
    bridge::BleAddr addr;
    bool enabled = false;         // Auto
};

void begin();                                    // init NimBLE and start the BLE task
bool request(const Request& r);                  // non-blocking; false if the request queue is full
WriteResult writeFrame(const uint8_t* frame, size_t len);
bool connected();
uint16_t mtu();
uint32_t connectionGeneration();                 // increments for every established connection
bridge::LinkInfo linkInfo();

}  // namespace ble_central
