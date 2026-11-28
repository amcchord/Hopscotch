#include "ble_central.h"

#include "third_party.h"

#include <atomic>
#include <cstring>

#include "bridge_config.h"
#include "bridge_json.h"
#include "bridge_runtime.h"
#include "hoplink.h"

namespace ble_central {
namespace {

using bridge::BleAddr;
using bridge::LinkInfo;
using bridge::LinkState;
using bridge::ScanEntry;

constexpr uint16_t NO_CONN = BLE_HS_CONN_HANDLE_NONE;
constexpr const char* NVS_NAMESPACE = "hopbridge";
constexpr const char* NVS_PEER_KEY = "peer";   // 6 address bytes (display order) + type

// --- Published to other tasks -------------------------------------------------
// The BLE task stores the attribute handles and MTU, then the connection
// handle (release). Readers load the connection handle first (acquire). The
// GAP listener clears the connection handle first on disconnect.
std::atomic<uint16_t> g_conn{NO_CONN};
std::atomic<uint16_t> g_rx_handle{0};
std::atomic<uint16_t> g_tx_handle{0};
std::atomic<uint16_t> g_mtu{0};
std::atomic<uint32_t> g_generation{0};
std::atomic<uint32_t> g_disconnect_seq{0};
std::atomic<int> g_disconnect_reason{0};
std::atomic<bool> g_congested{false};   // last write ran out of NimBLE buffers

portMUX_TYPE g_info_mux = portMUX_INITIALIZER_UNLOCKED;
LinkInfo g_info;   // written by the BLE task only, under g_info_mux

portMUX_TYPE g_scan_mux = portMUX_INITIALIZER_UNLOCKED;
bridge::ScanTable<bridge::SCAN_TABLE_SIZE> g_scan;   // filled on the NimBLE host task

QueueHandle_t g_requests = nullptr;
NimBLEClient* g_client = nullptr;
NimBLEUUID g_service_uuid;
ble_gap_event_listener g_listener;

template <typename F>
void updateInfo(F&& f) {
    portENTER_CRITICAL(&g_info_mux);
    f(g_info);
    portEXIT_CRITICAL(&g_info_mux);
}

BleAddr fromNimble(const NimBLEAddress& a) {
    BleAddr out;
    const uint8_t* le = a.getNative();   // little-endian
    for (int i = 0; i < 6; ++i) out.b[i] = le[5 - i];
    out.type = a.getType();
    out.valid = true;
    return out;
}

NimBLEAddress toNimble(const BleAddr& a) {
    uint8_t display[6];
    memcpy(display, a.b, sizeof display);
    return NimBLEAddress(display, a.type);   // reverses into NimBLE order
}

// --- NimBLE host task callbacks ---------------------------------------------------
// Notifications are taken here rather than through NimBLERemoteCharacteristic's
// callback: os_mbuf_copydata() handles fragmented mbuf chains, and the copy
// lands directly in the queue slot (no allocation, no std::function).
int onGapEvent(struct ble_gap_event* event, void*) {
    switch (event->type) {
        case BLE_GAP_EVENT_NOTIFY_RX: {
            if (event->notify_rx.indication) return 0;
            if (event->notify_rx.conn_handle != g_conn.load(std::memory_order_acquire)) return 0;
            if (event->notify_rx.attr_handle != g_tx_handle.load(std::memory_order_relaxed)) return 0;
            runtime::counters.from_robot.fetch_add(1, std::memory_order_relaxed);
            const uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
            bridge::FrameSlot* slot = len >= hoplink::FRAME_HEADER && len <= hoplink::MAX_FRAME ? runtime::notifyQueue.reserve() : nullptr;
            if (!slot || os_mbuf_copydata(event->notify_rx.om, 0, len, slot->data) != 0) {
                runtime::counters.from_robot_drop.fetch_add(1, std::memory_order_relaxed);
                return 0;
            }
            slot->len = len;
            runtime::notifyQueue.commit();
            runtime::wakeSerial();
            return 0;
        }
        case BLE_GAP_EVENT_DISCONNECT: {
            const uint16_t conn = g_conn.load(std::memory_order_acquire);
            if (conn == NO_CONN || event->disconnect.conn.conn_handle != conn) return 0;
            g_conn.store(NO_CONN, std::memory_order_release);
            g_rx_handle.store(0, std::memory_order_relaxed);
            g_tx_handle.store(0, std::memory_order_relaxed);
            g_disconnect_reason.store(event->disconnect.reason, std::memory_order_relaxed);
            g_disconnect_seq.fetch_add(1, std::memory_order_release);
            return 0;
        }
        default:
            return 0;
    }
}

class ScanCallbacks final : public NimBLEAdvertisedDeviceCallbacks {
public:
    void onResult(NimBLEAdvertisedDevice* device) override {
        const bool service = device->isAdvertisingService(g_service_uuid);
        const std::string name = device->haveName() ? device->getName() : std::string();
        if (!service && !bridge::robotName(name.c_str())) return;
        ScanEntry e;
        e.addr = fromNimble(device->getAddress());
        const int rssi = device->getRSSI();
        e.rssi = static_cast<int8_t>(rssi < -127 ? -127 : (rssi > 20 ? 20 : rssi));
        bridge::sanitizeName(e.name, sizeof e.name, name.data(), name.size());
        e.service = service;
        portENTER_CRITICAL(&g_scan_mux);
        g_scan.add(e);
        portEXIT_CRITICAL(&g_scan_mux);
    }
};
ScanCallbacks g_scan_callbacks;

// --- BLE task state (only touched by the BLE task) --------------------------------
struct ScanJob {
    bool active = false;
    bool report = false;        // emit a scan event when done
    bool connect = false;       // connect when done (or as soon as the wanted robot is seen)
    bool manual = false;        // host/button requested: failures are reported as errors
    bool has_target = false;
    BleAddr target;
    uint32_t deadline = 0;
};

ScanJob g_job;
bridge::Backoff g_backoff;
bridge::RateLimiter g_no_robot_log(30000);
bool g_auto = true;
bool g_retry_pending = true;     // connect attempt scheduled for g_next_attempt
uint32_t g_next_attempt = 0;
bool g_announced = false;        // a "connected" event was emitted for the current link
bool g_local_disconnect = false;
bool g_reconnect_now = false;
bool g_switch_pending = false;   // connect to g_switch_target after the current link drops
BleAddr g_switch_target;
uint32_t g_connected_since = 0;
uint32_t g_handled_disconnects = 0;
uint32_t g_last_refresh = 0;
BleAddr g_last;                  // last successfully connected peer (NVS)

bool isConnected() { return g_conn.load(std::memory_order_acquire) != NO_CONN && g_announced; }

void publishState(uint32_t now) {
    LinkState s = LinkState::Idle;
    if (isConnected()) s = LinkState::Connected;
    else if (g_job.active) s = LinkState::Scanning;
    const uint32_t retry = (!isConnected() && !g_job.active && g_auto && g_retry_pending)
        ? (bridge::counterReached(now, g_next_attempt) ? 0 : g_next_attempt - now) : 0;
    updateInfo([&](LinkInfo& i) {
        if (i.state != LinkState::Connecting) i.state = s;
        i.auto_on = g_auto;
        i.retry_in_ms = retry;
        i.last = g_last;
    });
}

void loadLastPeer() {
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, true)) return;
    uint8_t raw[7];
    if (prefs.getBytes(NVS_PEER_KEY, raw, sizeof raw) == sizeof raw) {
        memcpy(g_last.b, raw, 6);
        g_last.type = raw[6];
        g_last.valid = true;
    }
    prefs.end();
}

void saveLastPeer(const BleAddr& a) {
    if (bridge::sameAddr(a, g_last) && a.type == g_last.type) return;   // avoid needless flash writes
    g_last = a;
    Preferences prefs;
    if (!prefs.begin(NVS_NAMESPACE, false)) return;
    uint8_t raw[7];
    memcpy(raw, a.b, 6);
    raw[6] = a.type;
    prefs.putBytes(NVS_PEER_KEY, raw, sizeof raw);
    prefs.end();
}

void scheduleRetry(uint32_t now) {
    g_retry_pending = g_auto;
    if (g_auto) g_next_attempt = now + g_backoff.next();
}

void stopScan() {
    // ble_gap_disc_cancel() rather than NimBLEScan::stop(): stop() frees the
    // pending-result list from this task while the host task may still be
    // delivering a report. The next start() clears that list safely.
    if (ble_gap_disc_active()) ble_gap_disc_cancel();
    g_job.active = false;
}

bool startScan(uint32_t now, uint32_t duration_ms) {
    portENTER_CRITICAL(&g_scan_mux);
    g_scan.clear();
    portEXIT_CRITICAL(&g_scan_mux);
    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setActiveScan(true);      // the name may only be in the scan response
    if (isConnected()) {            // leave airtime for the link
        scan->setInterval(100);
        scan->setWindow(30);
    } else {
        scan->setInterval(40);
        scan->setWindow(40);
    }
    scan->setMaxResults(0);         // results only via callback; NimBLE keeps no list
    // Report every advertisement (the table dedupes): with controller-level
    // duplicate filtering, one missed scan response would hide a robot whose
    // name is only in the scan response for the rest of the scan.
    scan->setDuplicateFilter(false);
    if (!scan->start(0, nullptr, false)) return false;
    g_job = ScanJob{};
    g_job.active = true;
    g_job.deadline = now + duration_ms;
    return true;
}

void extendScan(uint32_t now, uint32_t duration_ms) {
    if (!bridge::counterReached(g_job.deadline, now + duration_ms)) g_job.deadline = now + duration_ms;
}

void startConnectJob(uint32_t now, bool has_target, const BleAddr& target, bool manual) {
    const uint32_t window = has_target ? bridge::DEFAULT_SCAN_S * 1000u : (manual ? bridge::MANUAL_SCAN_MS : bridge::AUTO_SCAN_MS);
    if (!g_job.active) {
        if (!startScan(now, window)) {
            if (manual) runtime::postMessage("error", "scan failed to start");
            scheduleRetry(now);
            return;
        }
    } else {
        extendScan(now, window);
    }
    g_job.connect = true;
    g_job.manual = manual;
    g_job.has_target = has_target;
    g_job.target = target;
    g_retry_pending = false;
}

void unpublish() {
    g_conn.store(NO_CONN, std::memory_order_release);
    g_rx_handle.store(0, std::memory_order_relaxed);
    g_tx_handle.store(0, std::memory_order_relaxed);
}

void refreshLinkInfo(uint32_t now) {
    g_last_refresh = now;
    const uint16_t conn = g_conn.load(std::memory_order_acquire);
    if (conn == NO_CONN) return;
    int8_t rssi = 0;
    const bool rssi_ok = ble_gap_conn_rssi(conn, &rssi) == 0;
    struct ble_gap_conn_desc desc;
    const bool desc_ok = ble_gap_conn_find(conn, &desc) == 0;
    const uint16_t mtu = ble_att_mtu(conn);
    if (mtu) g_mtu.store(mtu, std::memory_order_relaxed);
    updateInfo([&](LinkInfo& i) {
        i.rssi = rssi;
        i.rssi_valid = rssi_ok;
        if (desc_ok) i.itvl = desc.conn_itvl;
        if (mtu) i.mtu = mtu;
    });
}

void connectFailed(uint32_t now, bool manual, const char* what, int rc) {
    unpublish();
    g_handled_disconnects = g_disconnect_seq.load(std::memory_order_acquire);
    if (g_client->isConnected()) g_client->disconnect();
    updateInfo([](LinkInfo& i) { i.state = LinkState::Idle; i.peer = BleAddr{}; i.name[0] = '\0'; });
    if (manual) runtime::postMessage("error", "%s (rc=%d)", what, rc);
    else runtime::postMessage("log", "%s (rc=%d)", what, rc);
    scheduleRetry(now);
}

// Blocking connection sequence (runs on the BLE task; a few seconds at most).
void connectTo(const ScanEntry& e, bool manual) {
    uint32_t now = millis();
    updateInfo([&](LinkInfo& i) {
        i.state = LinkState::Connecting;
        i.peer = e.addr;
        memcpy(i.name, e.name, sizeof i.name);
        i.rssi = e.rssi;
        i.rssi_valid = true;
    });
    char addr_text[bridge::ADDR_TEXT];
    bridge::formatAddr(e.addr, addr_text);
    runtime::postMessage("log", "connecting %s rssi %d", addr_text, e.rssi);

    const uint32_t seq = g_disconnect_seq.load(std::memory_order_acquire);
    g_client->setConnectionParams(bridge::CONN_ITVL_MIN, bridge::CONN_ITVL_MAX, bridge::CONN_LATENCY, bridge::SUPERVISION_TIMEOUT);
    if (!g_client->connect(toNimble(e.addr), true)) {
        connectFailed(millis(), manual, "connect failed", g_client->getLastError());
        return;
    }
    g_client->setDataLen(bridge::DATA_LEN_OCTETS);   // DLE: one 244-byte frame per LL packet

    NimBLERemoteService* svc = g_client->getService(g_service_uuid);
    NimBLERemoteCharacteristic* rx = svc ? svc->getCharacteristic(hoplink::RX_UUID) : nullptr;
    NimBLERemoteCharacteristic* tx = svc ? svc->getCharacteristic(hoplink::TX_UUID) : nullptr;
    if (!rx || !tx || !tx->canNotify() || !rx->canWriteNoResponse()) {
        connectFailed(millis(), manual, "hoplink service not found", 0);
        return;
    }
    const uint16_t mtu = g_client->getMTU();
    g_mtu.store(mtu, std::memory_order_relaxed);
    g_rx_handle.store(rx->getHandle(), std::memory_order_relaxed);
    g_tx_handle.store(tx->getHandle(), std::memory_order_relaxed);
    g_conn.store(g_client->getConnId(), std::memory_order_release);   // notifications flow from here

    if (!tx->subscribe(true, nullptr, true)) {
        connectFailed(millis(), manual, "subscribe failed", 0);
        return;
    }
    if (g_disconnect_seq.load(std::memory_order_acquire) != seq || !g_client->isConnected()) {
        connectFailed(millis(), manual, "dropped during setup", g_disconnect_reason.load());
        return;
    }

    now = millis();
    g_announced = true;
    g_connected_since = now;
    g_handled_disconnects = g_disconnect_seq.load(std::memory_order_acquire);
    g_generation.fetch_add(1, std::memory_order_release);
    refreshLinkInfo(now);
    updateInfo([](LinkInfo& i) { i.state = LinkState::Connected; ++i.connects; });
    saveLastPeer(e.addr);
    publishState(now);

    char json[hoplink::MAX_BRIDGE_JSON + 1];
    const LinkInfo info = linkInfo();
    runtime::postEvent(json, bridge::buildConnectedEvent(json, sizeof json, info));
    if (mtu < hoplink::PREFERRED_MTU)
        runtime::postMessage("log", "mtu %u < %u: robot will not stream full frames", static_cast<unsigned>(mtu),
                             static_cast<unsigned>(hoplink::PREFERRED_MTU));
}

void handleDisconnect(uint32_t now) {
    const uint32_t seq = g_disconnect_seq.load(std::memory_order_acquire);
    if (seq == g_handled_disconnects) return;
    g_handled_disconnects = seq;
    if (!g_announced) return;
    g_announced = false;
    const int reason = g_disconnect_reason.load(std::memory_order_relaxed);
    const bool local = g_local_disconnect;
    g_local_disconnect = false;
    updateInfo([&](LinkInfo& i) {
        i.state = LinkState::Idle;
        i.peer = BleAddr{};
        i.name[0] = '\0';
        i.rssi_valid = false;
        ++i.disconnects;
        i.last_reason = reason;
    });
    runtime::clearRobotView();
    char json[hoplink::MAX_BRIDGE_JSON + 1];
    // Ordered after every notification already queued, so the host sees the
    // last frames before the link went away.
    runtime::postEvent(json, bridge::buildDisconnectedEvent(json, sizeof json, reason, local));

    g_backoff.connectionEnded(now - g_connected_since);
    if (g_switch_pending) {
        g_switch_pending = false;
        startConnectJob(now, true, g_switch_target, true);
    } else if (g_reconnect_now) {
        g_reconnect_now = false;
        g_backoff.reset();
        g_retry_pending = true;
        g_next_attempt = now;
    } else {
        scheduleRetry(now);
    }
}

void finishScan(uint32_t now, const ScanEntry* early) {
    stopScan();
    ScanEntry sorted[bridge::SCAN_TABLE_SIZE];
    portENTER_CRITICAL(&g_scan_mux);
    const size_t n = g_scan.sorted(sorted, bridge::SCAN_TABLE_SIZE);
    portEXIT_CRITICAL(&g_scan_mux);
    const ScanJob job = g_job;
    if (job.report) {
        char json[hoplink::MAX_BRIDGE_JSON + 1];
        runtime::postEvent(json, bridge::buildScanEvent(json, sizeof json, sorted, n));
    }
    if (!job.connect || isConnected()) return;

    const ScanEntry* chosen = early;
    for (size_t i = 0; !chosen && i < n; ++i) {
        if (job.has_target ? bridge::sameAddr(sorted[i].addr, job.target) : (!job.manual && bridge::sameAddr(sorted[i].addr, g_last)))
            chosen = &sorted[i];
    }
    if (!chosen && !job.has_target && n) chosen = &sorted[0];   // strongest
    if (!chosen) {
        if (job.manual) {
            char addr_text[bridge::ADDR_TEXT];
            bridge::formatAddr(job.target, addr_text);
            if (job.has_target) runtime::postMessage("error", "robot %s not found", addr_text);
            else runtime::postMessage("error", "no robot found");
        } else if (g_no_robot_log.allow(now)) {
            runtime::postMessage("log", "no robot found; retrying");
        }
        scheduleRetry(now);
        return;
    }
    const ScanEntry target = *chosen;
    connectTo(target, job.manual);
}

void serviceScan(uint32_t now) {
    if (!g_job.active) return;
    // A connect-only scan ends as soon as the wanted robot shows up: the
    // requested address, or (automatic reconnect) the remembered one.
    if (g_job.connect && !g_job.report) {
        ScanEntry found;
        bool have = false;
        const BleAddr* want = g_job.has_target ? &g_job.target : (!g_job.manual && g_last.valid ? &g_last : nullptr);
        if (want) {
            portENTER_CRITICAL(&g_scan_mux);
            const ScanEntry* e = g_scan.find(*want);
            if (e) { found = *e; have = true; }
            portEXIT_CRITICAL(&g_scan_mux);
        }
        if (have) { finishScan(now, &found); return; }
    }
    if (bridge::counterReached(now, g_job.deadline) || !ble_gap_disc_active()) finishScan(now, nullptr);
}

void handleRequest(const Request& r, uint32_t now) {
    switch (r.kind) {
        case RequestKind::Scan: {
            const uint8_t seconds = r.seconds ? r.seconds : bridge::DEFAULT_SCAN_S;
            if (g_job.active) {
                extendScan(now, seconds * 1000u);
            } else if (!startScan(now, seconds * 1000u)) {
                runtime::postMessage("error", "scan failed to start");
                break;
            }
            g_job.report = true;
            break;
        }
        case RequestKind::Connect:
            if (isConnected()) {
                const BleAddr peer = linkInfo().peer;
                if (!r.has_addr || bridge::sameAddr(r.addr, peer)) {
                    char json[hoplink::MAX_BRIDGE_JSON + 1];
                    const LinkInfo info = linkInfo();
                    runtime::postEvent(json, bridge::buildConnectedEvent(json, sizeof json, info));
                    break;
                }
                g_switch_pending = true;           // different robot: drop this link first
                g_switch_target = r.addr;
                g_local_disconnect = true;
                g_client->disconnect();
                break;
            }
            startConnectJob(now, r.has_addr, r.addr, true);
            break;
        case RequestKind::Disconnect:
            // An explicit disconnect also pauses automatic reconnection until
            // the next connect / auto / button-B request.
            g_auto = false;
            g_retry_pending = false;
            g_switch_pending = false;
            if (g_job.active && g_job.connect) {
                g_job.connect = false;
                if (!g_job.report) stopScan();
            }
            if (isConnected()) {
                g_local_disconnect = true;
                g_client->disconnect();
            } else {
                publishState(now);
                runtime::postStatus();
            }
            break;
        case RequestKind::Auto:
            g_auto = r.enabled;
            if (g_auto) {
                g_backoff.reset();
                if (!isConnected() && !(g_job.active && g_job.connect)) { g_retry_pending = true; g_next_attempt = now; }
            } else {
                g_retry_pending = false;
                if (g_job.active && g_job.connect && !g_job.manual) {
                    g_job.connect = false;
                    if (!g_job.report) stopScan();
                }
            }
            publishState(now);
            runtime::postStatus();
            break;
        case RequestKind::Reconnect:
            g_auto = true;
            g_backoff.reset();
            runtime::postMessage("log", "reconnect requested");
            if (isConnected()) {
                g_reconnect_now = true;
                g_local_disconnect = true;
                g_client->disconnect();
            } else if (!(g_job.active && g_job.connect)) {
                g_retry_pending = true;
                g_next_attempt = now;
            }
            break;
    }
}

void bleTask(void*) {
    loadLastPeer();
    g_next_attempt = millis() + 300;   // let the host stack sync first
    for (;;) {
        Request r;
        if (xQueueReceive(g_requests, &r, pdMS_TO_TICKS(g_job.active ? 10 : 25)) == pdTRUE) handleRequest(r, millis());
        const uint32_t now = millis();
        handleDisconnect(now);
        serviceScan(now);
        if (!isConnected() && !g_job.active && g_auto && g_retry_pending && bridge::counterReached(now, g_next_attempt)) {
            if (ble_hs_synced()) startConnectJob(now, false, BleAddr{}, false);
            else g_next_attempt = now + 100;
        }
        if (isConnected() && bridge::elapsed(now, g_last_refresh) >= bridge::LINK_INFO_REFRESH_MS) refreshLinkInfo(now);
        publishState(now);
    }
}

}  // namespace

void begin() {
    NimBLEDevice::init(bridge::BLE_LOCAL_NAME);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
    NimBLEDevice::setMTU(hoplink::PREFERRED_MTU);
    g_service_uuid = NimBLEUUID(hoplink::SERVICE_UUID);
    ble_gap_event_listener_register(&g_listener, onGapEvent, nullptr);

    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setAdvertisedDeviceCallbacks(&g_scan_callbacks, false);

    g_client = NimBLEDevice::createClient();
    g_client->setConnectTimeout(bridge::CONNECT_TIMEOUT_S);
    g_client->setConnectionParams(bridge::CONN_ITVL_MIN, bridge::CONN_ITVL_MAX, bridge::CONN_LATENCY, bridge::SUPERVISION_TIMEOUT);

    g_requests = xQueueCreate(8, sizeof(Request));
    // Core 0 with the NimBLE host and controller; below the host's priority so
    // notification handling always wins over connection management.
    xTaskCreatePinnedToCore(bleTask, "ble", 8192, nullptr, 2, nullptr, 0);
}

bool request(const Request& r) { return g_requests && xQueueSend(g_requests, &r, 0) == pdTRUE; }

WriteResult writeFrame(const uint8_t* frame, size_t len) {
    const uint16_t conn = g_conn.load(std::memory_order_acquire);
    const uint16_t handle = g_rx_handle.load(std::memory_order_relaxed);
    if (conn == NO_CONN || !handle) return WriteResult::NotConnected;
    if (len == 0 || len + 3 > g_mtu.load(std::memory_order_relaxed)) return WriteResult::TooLong;
    const uint32_t start = millis();
    for (;;) {
        const int rc = ble_gattc_write_no_rsp_flat(conn, handle, frame, static_cast<uint16_t>(len));
        if (rc == 0) {
            g_congested.store(false, std::memory_order_relaxed);
            return WriteResult::Ok;
        }
        if (rc == BLE_HS_ENOTCONN) return WriteResult::NotConnected;
        if (rc != BLE_HS_ENOMEM && rc != BLE_HS_EBUSY) return WriteResult::Failed;
        // Out of NimBLE buffers: the controller is still sending earlier
        // writes. Wait briefly (bounded) for one to complete. Once a wait has
        // timed out, fail fast until a write succeeds again, so a host that
        // floods a congested link cannot stall the serial task (and with it
        // robot -> host traffic) for 20 ms per frame.
        if (g_congested.load(std::memory_order_relaxed) || bridge::elapsed(millis(), start) >= bridge::BLE_WRITE_RETRY_MS) {
            g_congested.store(true, std::memory_order_relaxed);
            return WriteResult::Busy;
        }
        vTaskDelay(1);
    }
}

// True as soon as frames can be written (including the brief subscription
// step before "connected" is announced), so STOP works as early as possible.
bool connected() { return g_conn.load(std::memory_order_acquire) != NO_CONN; }

uint16_t mtu() { return g_mtu.load(std::memory_order_relaxed); }

uint32_t connectionGeneration() { return g_generation.load(std::memory_order_acquire); }

LinkInfo linkInfo() {
    portENTER_CRITICAL(&g_info_mux);
    const LinkInfo info = g_info;
    portEXIT_CRITICAL(&g_info_mux);
    return info;
}

}  // namespace ble_central
