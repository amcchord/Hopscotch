#pragma once
// Pure bridge state and policy helpers (no Arduino, no allocation): shared
// snapshot types, rate meters, reconnect backoff, error rate limiting, the
// StatusReq poller and the scan candidate table. All times are free-running
// millisecond counters compared wrap-safely.
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "ble_addr.h"
#include "bridge_config.h"

namespace bridge {

inline uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }

// Connection interval (1.25 ms units) in hundredths of a millisecond.
inline long long intervalHundredthsMs(uint16_t itvl_units) { return static_cast<long long>(itvl_units) * 125; }

// ---------------------------------------------------------------------------
// Shared snapshots
// ---------------------------------------------------------------------------
enum class LinkState : uint8_t { Idle, Scanning, Connecting, Connected };

inline const char* linkStateName(LinkState s) {
    switch (s) {
        case LinkState::Scanning: return "scanning";
        case LinkState::Connecting: return "connecting";
        case LinkState::Connected: return "connected";
        default: return "idle";
    }
}

// Copy of the BLE side's state, taken under a lock by whoever reports it.
struct LinkInfo {
    LinkState state = LinkState::Idle;
    BleAddr peer;              // current/target peer (valid while connecting/connected)
    BleAddr last;              // last successfully connected peer (NVS)
    char name[NAME_CHARS + 1] = {};
    int8_t rssi = 0;
    bool rssi_valid = false;
    uint16_t mtu = 0;
    uint16_t itvl = 0;         // connection interval, 1.25 ms units
    bool auto_on = true;
    uint32_t connects = 0, disconnects = 0;
    int last_reason = 0;       // NimBLE disconnect reason of the last drop
    uint32_t retry_in_ms = 0;  // time to next automatic attempt (0 = none pending)
};

// Counters updated lock-free from several tasks.
struct BridgeCounters {
    std::atomic<uint32_t> to_robot{0};        // frames written to the robot RX characteristic
    std::atomic<uint32_t> to_robot_drop{0};   // host frames not delivered (not connected / too long / busy)
    std::atomic<uint32_t> own_frames{0};      // bridge-originated frames (StatusReq polls, STOP Disarm)
    std::atomic<uint32_t> from_robot{0};      // notifications received from the robot
    std::atomic<uint32_t> from_robot_drop{0}; // notifications lost to a full queue
    std::atomic<uint32_t> host_packets{0};    // valid serial packets from the host
    std::atomic<uint32_t> decode_errors{0};   // serial packets rejected (COBS/CRC/length/channel)
    std::atomic<uint32_t> events_dropped{0};  // bridge JSON events lost to a full queue
};

struct CounterSnapshot {
    uint32_t to_robot = 0, to_robot_drop = 0, own_frames = 0, from_robot = 0, from_robot_drop = 0;
    uint32_t host_packets = 0, decode_errors = 0, events_dropped = 0;
};

inline CounterSnapshot snapshotCounters(const BridgeCounters& c) {
    CounterSnapshot s;
    s.to_robot = c.to_robot.load(std::memory_order_relaxed);
    s.to_robot_drop = c.to_robot_drop.load(std::memory_order_relaxed);
    s.own_frames = c.own_frames.load(std::memory_order_relaxed);
    s.from_robot = c.from_robot.load(std::memory_order_relaxed);
    s.from_robot_drop = c.from_robot_drop.load(std::memory_order_relaxed);
    s.host_packets = c.host_packets.load(std::memory_order_relaxed);
    s.decode_errors = c.decode_errors.load(std::memory_order_relaxed);
    s.events_dropped = c.events_dropped.load(std::memory_order_relaxed);
    return s;
}

// ---------------------------------------------------------------------------
// Rates and timers
// ---------------------------------------------------------------------------
// Events per second from a monotonically increasing counter, recomputed once
// per >= 1 s window (stable numbers for a 5 Hz display).
class RateMeter {
public:
    void update(uint32_t now, uint32_t total) {
        if (!started_) { started_ = true; last_ms_ = now; last_total_ = total; return; }
        const uint32_t dt = elapsed(now, last_ms_);
        if (dt < 1000) return;
        rate_ = static_cast<uint32_t>(static_cast<uint64_t>(total - last_total_) * 1000u / dt);
        last_ms_ = now;
        last_total_ = total;
    }
    uint32_t rate() const { return rate_; }

private:
    bool started_ = false;
    uint32_t last_ms_ = 0, last_total_ = 0, rate_ = 0;
};

// Reconnect delays: 250 ms, 0.5, 1, 2, 4, then 8 s. A connection that lasted
// at least STABLE_CONNECTION_MS resets the sequence, so a robot that accepts
// and then immediately drops the link is not hammered.
class Backoff {
public:
    uint32_t next() {
        const uint32_t d = kSteps[step_];
        if (step_ + 1 < kCount) ++step_;
        return d;
    }
    void reset() { step_ = 0; }
    void connectionEnded(uint32_t lasted_ms) { if (lasted_ms >= STABLE_CONNECTION_MS) reset(); }
    uint32_t peek() const { return kSteps[step_]; }

private:
    static constexpr size_t kCount = 6;
    static constexpr uint32_t kSteps[kCount] = {250, 500, 1000, 2000, 4000, 8000};
    size_t step_ = 0;
};

// Allows one event per period; counts what it suppressed in between.
class RateLimiter {
public:
    explicit RateLimiter(uint32_t period_ms = ERROR_RATE_LIMIT_MS) : period_(period_ms) {}
    bool allow(uint32_t now) {
        if (armed_ && elapsed(now, last_) < period_) { ++suppressed_; return false; }
        armed_ = true;
        last_ = now;
        return true;
    }
    uint32_t suppressed() const { return suppressed_; }

private:
    uint32_t period_, last_ = 0, suppressed_ = 0;
    bool armed_ = false;
};

// Serial traffic from the host within HOST_ACTIVE_MS.
class HostActivity {
public:
    void touch(uint32_t now) { last_.store(now, std::memory_order_relaxed); seen_.store(true, std::memory_order_relaxed); }
    bool active(uint32_t now) const {
        return seen_.load(std::memory_order_relaxed) && elapsed(now, last_.load(std::memory_order_relaxed)) < HOST_ACTIVE_MS;
    }

private:
    std::atomic<uint32_t> last_{0};
    std::atomic<bool> seen_{false};
};

// Decides when the bridge itself sends StatusReq to keep its display fresh.
// Status frames that arrive while none of our polls is outstanding come from
// host-requested streaming (StreamCfg) or host StatusReq; as long as those
// keep arriving the bridge stays quiet. Otherwise it polls at 2 Hz. Our own
// replies are not counted as host-driven, so polling settles at a steady
// 2 Hz instead of oscillating.
class StatusPoller {
public:
    void onStatusFrame(uint32_t now) {
        if (outstanding_ && elapsed(now, last_poll_) < STATUS_POLL_REPLY_MS) { outstanding_ = false; return; }
        outstanding_ = false;
        last_external_ = now;
        have_external_ = true;
    }
    bool due(uint32_t now, bool connected) const {
        if (!connected) return false;
        if (have_external_ && elapsed(now, last_external_) < STATUS_STALE_MS) return false;
        return !polled_ || elapsed(now, last_poll_) >= STATUS_POLL_MS;
    }
    void onPollSent(uint32_t now) { polled_ = true; outstanding_ = true; last_poll_ = now; }
    void onConnected(uint32_t now) {
        // Give a host that is already streaming a moment to show itself, then poll.
        have_external_ = false; polled_ = true; outstanding_ = false; last_poll_ = now - STATUS_POLL_MS + 200;
    }
    bool polling(uint32_t now) const { return !have_external_ || elapsed(now, last_external_) >= STATUS_STALE_MS; }

private:
    uint32_t last_external_ = 0, last_poll_ = 0;
    bool have_external_ = false, polled_ = false, outstanding_ = false;
};

// ---------------------------------------------------------------------------
// Scan candidates
// ---------------------------------------------------------------------------
struct ScanEntry {
    BleAddr addr;
    char name[NAME_CHARS + 1] = {};
    int8_t rssi = -127;
    bool service = false;   // advertised the hoplink service UUID (else matched by name)
};

// Small table of robots seen during one scan. Duplicate addresses update in
// place (latest RSSI). When full, a new entry replaces the weakest one if it
// is stronger.
template <size_t N>
class ScanTable {
public:
    void clear() { count_ = 0; }
    size_t size() const { return count_; }
    const ScanEntry& operator[](size_t i) const { return entries_[i]; }

    void add(const ScanEntry& e) {
        if (!e.addr.valid) return;
        for (size_t i = 0; i < count_; ++i) {
            if (sameAddr(entries_[i].addr, e.addr)) {
                entries_[i].rssi = e.rssi;
                entries_[i].addr.type = e.addr.type;
                entries_[i].service = entries_[i].service || e.service;
                if (e.name[0]) memcpy(entries_[i].name, e.name, sizeof e.name);
                return;
            }
        }
        if (count_ < N) { entries_[count_++] = e; return; }
        size_t weakest = 0;
        for (size_t i = 1; i < N; ++i) if (entries_[i].rssi < entries_[weakest].rssi) weakest = i;
        if (e.rssi > entries_[weakest].rssi) entries_[weakest] = e;
    }

    const ScanEntry* find(const BleAddr& a) const {
        for (size_t i = 0; i < count_; ++i) if (sameAddr(entries_[i].addr, a)) return &entries_[i];
        return nullptr;
    }

    const ScanEntry* strongest() const {
        const ScanEntry* best = nullptr;
        for (size_t i = 0; i < count_; ++i) if (!best || entries_[i].rssi > best->rssi) best = &entries_[i];
        return best;
    }

    // Copies entries out sorted strongest first; returns the count copied.
    size_t sorted(ScanEntry* out, size_t cap) const {
        const size_t n = count_ < cap ? count_ : cap;
        bool used[N] = {};
        for (size_t k = 0; k < n; ++k) {
            size_t best = N;
            for (size_t i = 0; i < count_; ++i)
                if (!used[i] && (best == N || entries_[i].rssi > entries_[best].rssi)) best = i;
            used[best] = true;
            out[k] = entries_[best];
        }
        return n;
    }

private:
    ScanEntry entries_[N];
    size_t count_ = 0;
};

// True for names the robot advertises ("Hopscotch", optionally with a suffix).
inline bool robotName(const char* name) {
    const size_t n = strlen(hoplink::DEVICE_NAME);
    return name && strncmp(name, hoplink::DEVICE_NAME, n) == 0;
}

// Printable-ASCII copy (anything else becomes '?'), always NUL-terminated.
inline void sanitizeName(char* dst, size_t cap, const char* src, size_t src_len) {
    if (!cap) return;
    size_t i = 0;
    for (; src && i < src_len && i + 1 < cap && src[i]; ++i) {
        const unsigned char c = static_cast<unsigned char>(src[i]);
        dst[i] = (c >= 0x20 && c < 0x7F) ? static_cast<char>(c) : '?';
    }
    dst[i] = '\0';
}

// ---------------------------------------------------------------------------
// Disconnect reasons. NimBLE reports controller (HCI) reasons as 0x200 + code.
// ---------------------------------------------------------------------------
constexpr int HS_HCI_ERR_BASE = 0x200;

inline bool isHciReason(int hs_reason) { return hs_reason >= HS_HCI_ERR_BASE && hs_reason < HS_HCI_ERR_BASE + 0x100; }

// Value reported as "reason": the HCI code when there is one, else NimBLE's code.
inline int reportedReason(int hs_reason) { return isHciReason(hs_reason) ? hs_reason - HS_HCI_ERR_BASE : hs_reason; }

inline const char* disconnectReasonText(int hs_reason) {
    if (!isHciReason(hs_reason)) {
        switch (hs_reason) {
            case 0: return "none";
            case 7: return "not connected";        // BLE_HS_ENOTCONN
            case 11: return "host reset";          // BLE_HS_EOS
            case 12: return "controller error";    // BLE_HS_ECONTROLLER
            case 13: return "host timeout";        // BLE_HS_ETIMEOUT
            case 19: return "HCI timeout";         // BLE_HS_ETIMEOUT_HCI
            case 22: return "host not synced";     // BLE_HS_ENOTSYNCED
            default: return "host error";
        }
    }
    switch (hs_reason - HS_HCI_ERR_BASE) {
        case 0x08: return "supervision timeout";
        case 0x13: return "remote terminated";
        case 0x14: return "remote low resources";
        case 0x15: return "remote power off";
        case 0x16: return "local terminated";
        case 0x1F: return "unspecified";
        case 0x22: return "LL response timeout";
        case 0x28: return "instant passed";
        case 0x3B: return "bad conn params";
        case 0x3D: return "MIC failure";
        case 0x3E: return "failed to establish";
        default: return "controller reason";
    }
}

}  // namespace bridge
