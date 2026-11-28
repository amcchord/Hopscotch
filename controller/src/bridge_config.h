#pragma once
// Core2 bridge build-time configuration. Pure C++ (no Arduino), shared by the
// firmware and tests/test_core2_bridge_native.cpp.
#include <cstddef>
#include <cstdint>

#include "hoplink.h"

#ifndef BRIDGE_GIT_SHA
#define BRIDGE_GIT_SHA "unknown"   // injected by scripts/bridge_version.py
#endif

namespace bridge {

constexpr const char* FW_NAME = "hopscotch-core2-bridge";
constexpr const char* FW_VERSION = "1.0.0";
constexpr const char* FW_BUILD = BRIDGE_GIT_SHA;
constexpr const char* BLE_LOCAL_NAME = "Hopscotch-Bridge";

// --- Queues ----------------------------------------------------------------
// Robot -> host notifications. 128 x 246 B ~= 31 KB of internal RAM, i.e.
// ~0.35 s of a saturated 921600-baud link, enough to ride out a display
// refresh or a host-side hiccup during a 40 KB/s log download.
constexpr size_t NOTIFY_QUEUE_FRAMES = 128;
// Bridge JSON events (rare and small); each slot holds one complete object.
constexpr size_t EVENT_QUEUE_DEPTH = 16;

// --- USB serial --------------------------------------------------------------
constexpr size_t SERIAL_RX_BUFFER = 8192;   // ~89 ms at 921600 baud
constexpr size_t SERIAL_TX_BUFFER = 8192;
// Headroom kept free in the UART TX ring buffer: the driver stores a small
// header per write, so "free space" slightly over-reports what fits without
// blocking.
constexpr size_t SERIAL_TX_SLACK = 32;
constexpr size_t SERIAL_READ_CHUNK = 512;   // bytes decoded per pass before servicing TX
constexpr uint32_t HOST_ACTIVE_MS = 2000;   // host indicator: serial bytes seen this recently

// --- Robot status display / polling -------------------------------------------
constexpr uint32_t STATUS_STALE_MS = 1000;  // no host-driven Status for this long -> poll
constexpr uint32_t STATUS_POLL_MS = 500;    // 2 Hz StatusReq while polling
constexpr uint32_t STATUS_POLL_REPLY_MS = 400;  // a Status this soon after a poll is our reply

// --- Error reporting ----------------------------------------------------------
constexpr uint32_t ERROR_RATE_LIMIT_MS = 1000;  // same error event at most once per second

// --- BLE central ----------------------------------------------------------------
constexpr uint16_t CONN_ITVL_MIN = 6;       // x1.25 ms = 7.5 ms
constexpr uint16_t CONN_ITVL_MAX = 12;      // x1.25 ms = 15 ms
constexpr uint16_t CONN_LATENCY = 0;
constexpr uint16_t SUPERVISION_TIMEOUT = 400;   // x10 ms = 4 s
constexpr uint8_t CONNECT_TIMEOUT_S = 4;
constexpr uint16_t DATA_LEN_OCTETS = 251;   // LE data length extension (BLE 4.2)
constexpr uint8_t DEFAULT_SCAN_S = 4;
constexpr uint8_t MAX_SCAN_S = 30;
constexpr uint32_t AUTO_SCAN_MS = 3000;     // one automatic connect attempt's scan window
constexpr uint32_t MANUAL_SCAN_MS = 2000;   // {"cmd":"connect"} without addr: pick strongest after this
constexpr uint32_t STABLE_CONNECTION_MS = 10000;  // connection this long resets reconnect backoff
constexpr uint32_t BLE_WRITE_RETRY_MS = 20; // retry window when NimBLE is out of buffers
constexpr uint32_t LINK_INFO_REFRESH_MS = 1000;   // RSSI / interval refresh while connected
constexpr size_t SCAN_TABLE_SIZE = 8;

// --- STOP -----------------------------------------------------------------------
constexpr uint32_t STOP_RETRY_MS = 500;     // keep retrying a failed Disarm write this long
constexpr uint32_t STOP_FEEDBACK_MS = 1500; // on-screen "STOP SENT" duration

// --- Display ----------------------------------------------------------------------
constexpr uint32_t UI_REFRESH_MS = 200;     // 5 Hz; only changed text lines are redrawn
constexpr size_t NAME_CHARS = 16;           // stored/displayed peer name length
constexpr size_t STATUS_NAME_CHARS = 12;    // peer name length in the status JSON

}  // namespace bridge
