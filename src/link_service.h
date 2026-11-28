#pragma once
// Bluetooth LE link service (NimBLE peripheral) for the Core2 bridge.
// Runs entirely on core 0: NimBLE host task plus one link task at priority 3.
// The control task (core 1) only exchanges bounded values through queues and
// atomics: snapshots, live samples, run events, the virtual-RC mailbox and
// marker/note requests. Flash access (saved-run copy, firmware update) uses
// the same control-owned MaintenanceGate as Wi-Fi. See docs/LINK_PROTOCOL.md.
#include <Arduino.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "balance_telemetry.h"
#include "hoplink.h"
#include "network_safety.h"
#include "network_snapshot.h"
#include "ota_progress.h"
#include "rc_source.h"

class LinkService {
public:
    struct Hooks {
        MaintenanceGate* gate = nullptr;
        size_t (*copyRawLog)(uint8_t* dst, size_t capacity) = nullptr; // under maintenance
        void (*disarm)() = nullptr;                                     // web-disarm path
        uint8_t channel_map[hoplink::CHANNEL_SLOTS] = {};
        bool wifi_enabled = true;
    };
    void begin(const Hooks& hooks);
    bool started() const { return _started.load(); }

    // Control task (core 1): non-blocking, bounded.
    void publish(const NetworkSnapshot& snapshot) { if (_snapshots) xQueueOverwrite(_snapshots, &snapshot); }
    void pushLiveSample(uint16_t index, const BalanceSample& sample);
    void pushRunEvent(hoplink::RunEventKind kind, uint32_t run_id, uint16_t marker, const char* text);
    bool takeMarkerRequest() { return _marker_request.exchange(false); }
    bool takeNote(char* out, size_t size);
    rc_source::VirtualRcMailbox& mailbox() { return _mailbox; }
    bool connected() const { return _connected.load(); }

    // Any core.
    OtaProgress otaProgress() const;
    bool otaActive() const { return _ota_active.load(); }

    // Internal: NimBLE callbacks and the link task. Connection state is an
    // atomic generation (never a droppable queue event); frames carry the
    // generation they arrived in so a stale frame cannot reach a new session.
    void enqueueFrame(const uint8_t* data, size_t len);
    void connectionChanged(bool subscribed);
    void setMtu(uint16_t mtu) { _mtu.store(mtu); }
    void setConnHandle(uint16_t handle) { _conn_handle.store(handle); }

private:
    friend class LinkRobotAdapter;
    friend class BleTransport;
    void run();
    Hooks _hooks;
    QueueHandle_t _inbound = nullptr, _snapshots = nullptr, _live = nullptr, _events = nullptr, _ota_progress = nullptr;
    rc_source::VirtualRcMailbox _mailbox;
    std::atomic<bool> _started{false}, _connected{false}, _marker_request{false}, _note_pending{false}, _ota_active{false};
    std::atomic<uint16_t> _mtu{23}, _conn_handle{0xFFFF};
    std::atomic<uint32_t> _conn_gen{0};
    std::atomic<bool> _subscribed{false};
    portMUX_TYPE _note_mux = portMUX_INITIALIZER_UNLOCKED;
    char _note[64] = {};
    std::atomic<uint32_t> _inbound_drops{0}, _live_drops{0};
};
