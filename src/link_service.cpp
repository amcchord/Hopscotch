#include "link_service.h"
#if __has_include("network_secrets.h")
#include "network_secrets.h"
#else
#error "Copy network_secrets.example.h to network_secrets.h and configure your device"
#endif
#include <NimBLEDevice.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <esp_random.h>
#include "link_session.h"
#include "link_status.h"

#ifndef HOP_GIT_SHA
#define HOP_GIT_SHA "unknown"
#endif

using hoplink::Code;

namespace {
LinkService* service = nullptr;
NimBLECharacteristic* txChar = nullptr;

struct Inbound {
    uint32_t gen;   // connection generation at arrival
    uint8_t len;
    uint8_t data[hoplink::MAX_FRAME];
};
struct LiveItem {
    uint16_t index;
    BalanceSample sample;
};
constexpr size_t RAW_LOG_CAPACITY = sizeof(BalanceLogFileHeader) + BALANCE_LOG_MAX_SAMPLES * sizeof(BalanceSample);
constexpr int INBOUND_DEPTH = 40;   // > OTA window (8 KiB / 238-byte chunks) while flash writes block

class ServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* server, ble_gap_conn_desc* desc) override {
        if (service) service->setConnHandle(desc->conn_handle);
        // Ask for LE data length extension from this side too: without it each
        // 244-byte frame is split into 27-byte link-layer packets (measured
        // 7.8 KB/s log download on hardware before this request was added).
        server->setDataLen(desc->conn_handle, 251);
    }
    void onDisconnect(NimBLEServer*, ble_gap_conn_desc*) override {
        if (!service) return;
        service->setConnHandle(0xFFFF);
        service->setMtu(23);
        service->connectionChanged(false);
    }
    void onMTUChange(uint16_t mtu, ble_gap_conn_desc*) override {
        if (service) service->setMtu(mtu);
    }
};
class RxCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* c, ble_gap_conn_desc*) override {
        if (!service) return;
        const NimBLEAttValue v = c->getValue();
        service->enqueueFrame(v.data(), v.length());
    }
};
class TxCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic*, ble_gap_conn_desc* desc, uint16_t value) override {
        if (!service) return;
        service->setConnHandle(desc->conn_handle);
        // A session starts once notifications are enabled, so no reply is lost.
        service->connectionChanged((value & 1) != 0);
    }
};
}  // namespace

// Sends notifications through the NimBLE host directly so a full mbuf pool is
// reported (and retried) instead of silently dropped.
class BleTransport : public hoplink_robot::LinkTransport {
public:
    explicit BleTransport(LinkService& s) : _s(s) {}
    bool send(const uint8_t* frame, size_t len) override {
        const uint16_t conn = _s._conn_handle.load();
        if (conn == 0xFFFF || !txChar) return true;              // nobody to deliver to
        if (len + 3 > _s._mtu.load()) return true;                 // never fits; drop
        if (os_msys_num_free() < 4) return false;                  // keep headroom for the host stack
        os_mbuf* om = ble_hs_mbuf_from_flat(frame, len);
        if (!om) return false;
        const int rc = ble_gattc_notify_custom(conn, txChar->getHandle(), om);  // consumes om
        return rc == 0;
    }
    uint16_t mtu() const override { return _s._mtu.load(); }
    void disconnect() override {
        const uint16_t conn = _s._conn_handle.load();
        if (conn != 0xFFFF) NimBLEDevice::getServer()->disconnect(conn);
    }
private:
    LinkService& _s;
};

class LinkRobotAdapter : public hoplink_robot::LinkRobot {
public:
    explicit LinkRobotAdapter(LinkService& s) : _s(s) {
        const esp_partition_t* running = esp_ota_get_running_partition();
        hoplink::copyText(_slot, sizeof(_slot), running ? running->label : "unknown");
    }
    uint32_t nowMs() override { return millis(); }
    void randomBytes(uint8_t* out, size_t len) override { esp_fill_random(out, len); }
    const char* token() override { return HOPSCOTCH_API_TOKEN; }
    void identity(hoplink::HelloRsp& r) override {
        r.telemetry_schema = BALANCE_LOG_SCHEMA_VERSION;
        r.sample_size = sizeof(BalanceSample);
        r.capabilities = hoplink::CAP_STATUS | hoplink::CAP_LIVE_SAMPLES | hoplink::CAP_RC_CONTROL
                       | hoplink::CAP_LOG_DOWNLOAD | hoplink::CAP_OTA | hoplink::CAP_BOOT_HEALTH
                       | hoplink::CAP_POSTURE
                       | (_s._hooks.wifi_enabled ? hoplink::CAP_WIFI : 0);
        hoplink::copyText(r.firmware, sizeof(r.firmware), "hopscotch");
        hoplink::copyText(r.git_sha, sizeof(r.git_sha), HOP_GIT_SHA);
        snprintf(r.build, sizeof(r.build), "%s %.5s", __DATE__, __TIME__);   // "Nov 28 2026 17:00" fits char[20]
        hoplink::copyText(r.slot, sizeof(r.slot), _slot);
        r.uptime_ms = millis();
        memcpy(r.channel_map, _s._hooks.channel_map, sizeof(r.channel_map));
        r.rc_source = static_cast<uint8_t>(_s._mailbox.source());
    }
    bool status(hoplink::Status& out) override {
        NetworkSnapshot snap;
        if (!_s._snapshots || xQueuePeek(_s._snapshots, &snap, 0) != pdTRUE) return false;
        const bool wifi = _s._hooks.wifi_enabled && WiFi.status() == WL_CONNECTED;
        link_status::fromSnapshot(snap, wifi, ESP.getFreeHeap(), out);
        return true;
    }
    void disarm() override { if (_s._hooks.disarm) _s._hooks.disarm(); }
    Code marker() override {
        NetworkSnapshot snap;
        if (!_s._snapshots || xQueuePeek(_s._snapshots, &snap, 0) != pdTRUE || !snap.balance_active) return Code::NotAllowed;
        _s._marker_request.store(true);
        return Code::Ok;
    }
    Code note(const char* text) override {
        portENTER_CRITICAL(&_s._note_mux);
        hoplink::copyText(_s._note, sizeof(_s._note), text);
        portEXIT_CRITICAL(&_s._note_mux);
        _s._note_pending.store(true);
        return Code::Ok;
    }
    void rcFrame(const uint16_t channels[16]) override { _s._mailbox.write(channels, millis()); }
    void rcReject() override { _s._mailbox.reject(); }
    void rcTake() override { _s._mailbox.requestTake(); }
    void rcRelease() override { _s._mailbox.requestRelease(); }
    void sessionChanged(bool connected, bool authenticated) override {
        _s._mailbox.setSession(connected, authenticated);
        _s._connected.store(connected);
    }
    bool rcState(uint32_t& version, hoplink::RcStateMsg& out) override {
        const uint32_t v = _s._mailbox.stateVersion();
        if (v == version) return false;
        version = v;
        out.source = static_cast<uint8_t>(_s._mailbox.source());
        out.reason = static_cast<uint8_t>(_s._mailbox.reason());
        uint16_t ch[16]; uint32_t rx = 0;
        const uint32_t age = _s._mailbox.read(ch, rx) == rc_source::VirtualRcMailbox::Read::Ok
                           ? rc_source::frameAge(millis(), rx) : 0xFFFF;
        out.frame_age_ms = age > 0xFFFF ? 0xFFFF : static_cast<uint16_t>(age);
        out.frames_received = _s._mailbox.frames();
        out.frames_rejected = _s._mailbox.rejected();
        return true;
    }
    bool peekLiveSample(uint16_t& index, uint8_t sample[240]) override {
        LiveItem item;
        if (!_s._live || xQueuePeek(_s._live, &item, 0) != pdTRUE) return false;
        index = item.index;
        memcpy(sample, &item.sample, sizeof(BalanceSample));
        return true;
    }
    void popLiveSample() override { LiveItem item; if (_s._live) xQueueReceive(_s._live, &item, 0); }
    bool nextRunEvent(hoplink::RunEventMsg& out) override {
        return _s._events && xQueueReceive(_s._events, &out, 0) == pdTRUE;
    }
    Code snapshotLog(const uint8_t*& data, size_t& size) override {
        if (!_s._hooks.copyRawLog || !_s._hooks.gate) return Code::Unsupported;
        if (!acquire(false)) return Code::NotAllowed;
        if (!_log) _log = static_cast<uint8_t*>(heap_caps_malloc(RAW_LOG_CAPACITY, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        const size_t n = _log ? _s._hooks.copyRawLog(_log, RAW_LOG_CAPACITY) : 0;
        // All flash reads are complete; the link drains the immutable PSRAM copy.
        _s._hooks.gate->release();
        if (!_log) return Code::Failed;
        if (!n) { releaseLog(); return Code::NoData; }
        data = _log; size = n;
        return Code::Ok;
    }
    void releaseLog() override { if (_log) { heap_caps_free(_log); _log = nullptr; } }
    Code otaBegin(uint32_t size, char* reason, size_t reason_len) override {
        const esp_partition_t* next = esp_ota_get_next_update_partition(nullptr);
        if (!next || size < 1024 || size > next->size) { snprintf(reason, reason_len, "invalid image size"); return Code::BadArgument; }
        if (!acquire(true)) { snprintf(reason, reason_len, "disarm first (maintenance denied)"); return Code::NotAllowed; }
        if (!Update.begin(size, U_FLASH)) {
            _s._hooks.gate->release();
            snprintf(reason, reason_len, "Update.begin failed");
            return Code::Failed;
        }
        _progress = {};
        _progress.total = size;
        publishOta(OtaPhase::Preparing);
        _s._ota_active.store(true);
        return Code::Ok;
    }
    bool otaWrite(const uint8_t* data, size_t len) override {
        if (Update.write(const_cast<uint8_t*>(data), len) != len) return false;
        _progress.received += len;
        if (millis() - _progress.updated_ms > 200) publishOta(OtaPhase::Receiving);
        return true;
    }
    Code otaEnd(char* reason, size_t reason_len) override {
        publishOta(OtaPhase::Verifying);
        if (!Update.end()) { snprintf(reason, reason_len, "ESP image verification failed"); return Code::Failed; }
        snprintf(reason, reason_len, "verified; rebooting");
        publishOta(OtaPhase::Rebooting);
        _restart_at = millis() + 1000;   // maintenance stays latched through reboot
        return Code::Ok;
    }
    void otaAbort(const char*) override {
        if (!_s._ota_active.load()) return;
        Update.abort();
        publishOta(OtaPhase::Failed);
        _s._ota_active.store(false);
        _s._hooks.gate->release();
    }
    void service() {
        if (_restart_at && static_cast<int32_t>(millis() - _restart_at) >= 0) ESP.restart();
    }

private:
    bool acquire(bool ota) {
        MaintenanceGate* gate = _s._hooks.gate;
        if (!gate->request(ota)) return false;
        const uint32_t start = millis();
        while (gate->pending() && millis() - start < 300) delay(1);
        if (gate->granted()) return true;
        gate->release();
        return false;
    }
    void publishOta(OtaPhase phase) {
        _progress.phase = phase;
        _progress.updated_ms = millis();
        if (phase == OtaPhase::Preparing) _progress.started_ms = _progress.updated_ms;
        if (_s._ota_progress) xQueueOverwrite(_s._ota_progress, &_progress);
    }
    LinkService& _s;
    char _slot[17] = {};
    uint8_t* _log = nullptr;
    OtaProgress _progress;
    uint32_t _restart_at = 0;
};

void LinkService::begin(const Hooks& hooks) {
    _hooks = hooks;
    service = this;
    _inbound = xQueueCreate(INBOUND_DEPTH, sizeof(Inbound));
    _snapshots = xQueueCreate(1, sizeof(NetworkSnapshot));
    _live = xQueueCreate(32, sizeof(LiveItem));
    _events = xQueueCreate(16, sizeof(hoplink::RunEventMsg));
    _ota_progress = xQueueCreate(1, sizeof(OtaProgress));
    if (!_inbound || !_snapshots || !_live || !_events || !_ota_progress || !_hooks.gate) {
        Serial.println("[Link] Allocation failed; Bluetooth link disabled");
        return;
    }
    _mailbox.publishState(hoplink::RcSource::Radio, hoplink::RcReason::None);
    // NimBLE's host task and controller are pinned to core 0 (sdkconfig and
    // nimconfig); initializing from a core-0 task keeps its interrupts there.
    if (xTaskCreatePinnedToCore([](void* p) { static_cast<LinkService*>(p)->run(); },
            "LinkTask", 8192, this, 1, nullptr, 0) != pdPASS)
        Serial.println("[Link] Task creation failed; Bluetooth link disabled");
}

void LinkService::enqueueFrame(const uint8_t* data, size_t len) {
    if (!_inbound || !_subscribed.load()) return;
    Inbound item;
    item.gen = _conn_gen.load();
    item.len = static_cast<uint8_t>(len > sizeof(item.data) ? 0 : len);   // oversize -> malformed (len 0)
    if (data && item.len) memcpy(item.data, data, item.len);
    if (xQueueSend(_inbound, &item, 0) != pdTRUE) _inbound_drops.fetch_add(1);
}

void LinkService::connectionChanged(bool subscribed) {
    _subscribed.store(subscribed);
    _conn_gen.fetch_add(1);   // the link task ends the old session and starts a new one
}

void LinkService::pushLiveSample(uint16_t index, const BalanceSample& sample) {
    if (!_live || !_connected.load()) return;
    LiveItem item{index, sample};
    if (xQueueSend(_live, &item, 0) != pdTRUE) _live_drops.fetch_add(1);
}

void LinkService::pushRunEvent(hoplink::RunEventKind kind, uint32_t run_id, uint16_t marker, const char* text) {
    if (!_events || !_connected.load()) return;
    hoplink::RunEventMsg e{};
    e.kind = static_cast<uint8_t>(kind);
    e.marker = marker;
    e.run_id = run_id;
    e.uptime_ms = millis();
    hoplink::copyText(e.text, sizeof(e.text), text);
    xQueueSend(_events, &e, 0);
}

bool LinkService::takeNote(char* out, size_t size) {
    if (!_note_pending.exchange(false)) return false;
    portENTER_CRITICAL(&_note_mux);
    hoplink::copyText(out, size, _note);
    portEXIT_CRITICAL(&_note_mux);
    return true;
}

OtaProgress LinkService::otaProgress() const {
    OtaProgress p;
    if (_ota_progress) xQueuePeek(_ota_progress, &p, 0);
    return p;
}

void LinkService::run() {
    NimBLEDevice::init(hoplink::DEVICE_NAME);
    NimBLEDevice::setMTU(hoplink::PREFERRED_MTU);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEServer* server = NimBLEDevice::createServer();
    server->setCallbacks(new ServerCallbacks());
    server->advertiseOnDisconnect(true);
    NimBLEService* svc = server->createService(hoplink::SERVICE_UUID);
    NimBLECharacteristic* rx = svc->createCharacteristic(hoplink::RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    txChar = svc->createCharacteristic(hoplink::TX_UUID, NIMBLE_PROPERTY::NOTIFY);
    rx->setCallbacks(new RxCallbacks());
    txChar->setCallbacks(new TxCallbacks());
    svc->start();
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->addServiceUUID(hoplink::SERVICE_UUID);
    adv->setScanResponse(true);
    adv->start();
    Serial.printf("[Link] Bluetooth LE advertising as %s on core %d\n", hoplink::DEVICE_NAME, xPortGetCoreID());
    _started.store(true);

    static BleTransport transport(*this);
    static LinkRobotAdapter robot(*this);
    static hoplink_robot::LinkSession session(robot, transport);
    // NimBLE init above ran at priority 1 so a stuck host sync cannot starve
    // the priority-2 network task; normal service runs at priority 3.
    vTaskPrioritySet(nullptr, 3);
    uint32_t seen_gen = _conn_gen.load();
    Inbound item;
    auto syncConnection = [&]() {
        const uint32_t gen = _conn_gen.load();
        if (gen == seen_gen) return;
        seen_gen = gen;
        // Any change ends the previous session (and its authentication).
        if (session.connected()) { session.onDisconnect(); Serial.println("[Link] Session ended"); }
        if (_subscribed.load()) { session.onConnect(); Serial.println("[Link] Session started"); }
    };
    for (;;) {
        syncConnection();
        if (xQueueReceive(_inbound, &item, pdMS_TO_TICKS(2)) == pdTRUE) {
            do {
                syncConnection();
                if (item.gen == seen_gen) session.onFrame(item.data, item.len);   // drop frames from an old connection
            } while (xQueueReceive(_inbound, &item, 0) == pdTRUE);
        }
        session.poll();
        robot.service();
    }
}
