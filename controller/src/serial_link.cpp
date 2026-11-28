#include "serial_link.h"

#include "third_party.h"

#include <atomic>

#include "ble_central.h"
#include "bridge_commands.h"
#include "bridge_config.h"
#include "bridge_runtime.h"
#include "hoplink.h"
#include "host_link.h"
#include "status_view.h"

namespace serial_link {
namespace {

using bridge::RateLimiter;

std::atomic<bool> g_polling{false};

class UartPort final : public bridge::SerialPort {
public:
    size_t read(uint8_t* buf, size_t cap) override {
        const int avail = Serial.available();
        if (avail <= 0) return 0;
        return Serial.read(buf, static_cast<size_t>(avail) < cap ? static_cast<size_t>(avail) : cap);
    }
    size_t writable() override {
        const int n = Serial.availableForWrite();
        return n > 0 ? static_cast<size_t>(n) : 0;
    }
    size_t write(const uint8_t* data, size_t len) override { return Serial.write(data, len); }
};

// Handles everything the host sends, and observes frames going back to it.
class Dispatcher final : public bridge::HostRxHandler, public bridge::FrameObserver {
public:
    uint32_t now = 0;
    bridge::StatusPoller poller;

    void onLinkFrame(const uint8_t* frame, size_t len) override {
        using ble_central::WriteResult;
        if (len >= 1 && frame[0] == static_cast<uint8_t>(hoplink::Type::RcTake)
            && runtime::stop_latched.load(std::memory_order_relaxed)) {
            runtime::counters.to_robot_drop.fetch_add(1, std::memory_order_relaxed);
            if (latched_.allow(now)) runtime::postMessage("error", "%s", "STOP latched on the Core2: press B to allow control");
            return;
        }
        const WriteResult r = ble_central::writeFrame(frame, len);
        if (r == WriteResult::Ok) {
            runtime::counters.to_robot.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        runtime::counters.to_robot_drop.fetch_add(1, std::memory_order_relaxed);
        switch (r) {
            case WriteResult::NotConnected:
                if (not_connected_.allow(now)) runtime::postMessage("error", "%s", "not connected");
                break;
            case WriteResult::TooLong:
                if (too_long_.allow(now))
                    runtime::postMessage("error", "frame of %u bytes exceeds MTU %u", static_cast<unsigned>(len), ble_central::mtu());
                break;
            case WriteResult::Busy:
                if (busy_.allow(now)) runtime::postMessage("error", "%s", "ble busy, frame dropped");
                break;
            default:
                if (failed_.allow(now)) runtime::postMessage("error", "%s", "ble write failed");
                break;
        }
    }

    void onBridgeJson(const char* json, size_t len) override { bridge_commands::handle(json, len); }

    void onFrameToHost(const uint8_t* frame, size_t len) override {
        bridge::RobotView view;
        if (bridge::decodeStatusFrame(frame, len, now, view)) {
            runtime::setRobotView(view);
            poller.onStatusFrame(now);
        }
    }

private:
    RateLimiter not_connected_, too_long_, busy_, failed_, latched_;
};

UartPort g_port;
bridge::HostRx g_rx;
bridge::HostTx g_tx;
Dispatcher g_dispatch;
uint8_t g_read_buf[bridge::SERIAL_READ_CHUNK];

void pollStatus(uint32_t now) {
    uint8_t frame[hoplink::FRAME_HEADER];
    const size_t n = hoplink::buildFrame(frame, sizeof frame, hoplink::Type::StatusReq, 0, nullptr, 0);
    if (ble_central::writeFrame(frame, n) == ble_central::WriteResult::Ok) {
        runtime::counters.to_robot.fetch_add(1, std::memory_order_relaxed);
        runtime::counters.own_frames.fetch_add(1, std::memory_order_relaxed);
    }
    g_dispatch.poller.onPollSent(now);   // keep the 2 Hz cadence even if a write failed
}

void serialTask(void*) {
    // A lone delimiter ends whatever boot noise the host decoder may hold.
    const uint8_t delimiter = 0;
    Serial.write(&delimiter, 1);
    runtime::postHello();
    uint32_t generation = 0;
    for (;;) {
        // Woken by new robot frames/events; otherwise poll the UART every tick.
        ulTaskNotifyTake(pdTRUE, 1);
        const uint32_t now = millis();
        g_dispatch.now = now;

        // Host -> bridge. Bounded per pass so the outbound side is serviced
        // even while the host is streaming.
        for (int pass = 0; pass < 8; ++pass) {
            const size_t n = g_port.read(g_read_buf, sizeof g_read_buf);
            if (!n) break;
            runtime::hostActivity.touch(now);
            g_rx.feed(g_read_buf, n, g_dispatch);
        }
        runtime::counters.decode_errors.store(g_rx.errors(), std::memory_order_relaxed);
        runtime::counters.host_packets.store(g_rx.packets(), std::memory_order_relaxed);

        // Display status polling (only while nobody else requests Status).
        const uint32_t gen = ble_central::connectionGeneration();
        if (gen != generation) {
            generation = gen;
            g_dispatch.poller.onConnected(now);
        }
        const bool linked = ble_central::connected();
        if (g_dispatch.poller.due(now, linked)) pollStatus(now);
        g_polling.store(linked && g_dispatch.poller.polling(now), std::memory_order_relaxed);

        // Bridge -> host.
        bridge::pumpOutbound(runtime::notifyQueue, runtime::eventQueue, g_tx, g_port, &g_dispatch);
    }
}

}  // namespace

void begin() {
    // Buffer sizes must be set before begin(). The TX ring buffer lets the
    // UART ISR drain while the task does other work; availableForWrite()
    // then reports ring-buffer space, which pumpOutbound() respects.
    Serial.setRxBufferSize(bridge::SERIAL_RX_BUFFER);
    Serial.setTxBufferSize(bridge::SERIAL_TX_BUFFER);
    Serial.begin(hoplink::SERIAL_BAUD);
    // Detach ets_printf/log_printf from UART0: any stray text would corrupt
    // the packet stream.
    Serial.setDebugOutput(false);
}

void start() {
    TaskHandle_t handle = nullptr;
    // Core 1, above the Arduino loop (UI) so drawing never delays the link.
    xTaskCreatePinnedToCore(serialTask, "serial", 6144, nullptr, 3, &handle, 1);
    runtime::setSerialTask(handle);
}

bool polling() { return g_polling.load(std::memory_order_relaxed); }

}  // namespace serial_link
