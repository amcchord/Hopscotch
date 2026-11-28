#pragma once
// CHAN_BRIDGE JSON: a bounded writer for the events the bridge emits and the
// interpretation of host commands. Pure C++ (no Arduino, no allocation).
// Parsing the command text itself is done with ArduinoJson in
// bridge_commands.cpp, which fills CommandFields; everything after that is
// here so it can be unit-tested natively.
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "ble_addr.h"
#include "bridge_config.h"
#include "bridge_logic.h"

namespace bridge {

// ---------------------------------------------------------------------------
// JsonWriter: builds one object of at most MAX_BRIDGE_JSON bytes. Every field
// is all-or-nothing: if it does not fit (leaving room for the closing
// brackets) it is omitted and truncated() becomes true, so the output is
// always valid JSON. Strings are reduced to printable ASCII (quote and
// backslash escaped); anything else becomes '?'.
// ---------------------------------------------------------------------------
class JsonWriter {
public:
    struct Mark { size_t len; uint8_t depth; bool first; };

    JsonWriter(char* buf, size_t cap)
        : buf_(buf), cap_(cap > hoplink::MAX_BRIDGE_JSON + 1 ? hoplink::MAX_BRIDGE_JSON + 1 : cap) {
        if (cap_ < 3) { cap_ = 0; return; }
        buf_[len_++] = '{';
        closers_[depth_] = '}';
        first_[depth_++] = true;
    }

    bool str(const char* key, const char* value, size_t max_chars = 64) {
        const Mark m = mark();
        if (!prefix(key) || !put('"') || !escaped(value, max_chars) || !put('"')) return fail(m);
        return true;
    }
    bool num(const char* key, long long value) {
        char tmp[24];
        snprintf(tmp, sizeof tmp, "%lld", value);
        return rawField(key, tmp);
    }
    // Fixed-point decimal: fixed("itvl", 750, 2) -> "itvl":7.50
    bool fixed(const char* key, long long scaled, unsigned decimals) {
        unsigned long long div = 1;
        for (unsigned i = 0; i < decimals; ++i) div *= 10;
        const bool neg = scaled < 0;
        const unsigned long long mag = neg ? 0ull - static_cast<unsigned long long>(scaled) : static_cast<unsigned long long>(scaled);
        char tmp[32];
        if (decimals == 0) snprintf(tmp, sizeof tmp, "%s%llu", neg ? "-" : "", mag);
        else snprintf(tmp, sizeof tmp, "%s%llu.%0*llu", neg ? "-" : "", mag / div, static_cast<int>(decimals), mag % div);
        return rawField(key, tmp);
    }
    bool flag(const char* key, bool value) { return rawField(key, value ? "true" : "false"); }

    // "key":[ ... ]  — array of objects; each element is opened with
    // beginObject() and closed with end(). Use mark()/rollback() to make a
    // whole element atomic.
    bool beginArray(const char* key) {
        const Mark m = mark();
        if (!prefix(key) || !open('[', ']')) return fail(m);
        return true;
    }
    bool beginObject() {
        const Mark m = mark();
        if (!separator() || !open('{', '}')) return fail(m);
        return true;
    }
    void end() {
        if (depth_ <= 1) return;
        buf_[len_++] = closers_[--depth_];   // room was reserved by open()
        first_[depth_ - 1] = false;
    }

    Mark mark() const { return {len_, depth_, depth_ ? first_[depth_ - 1] : true}; }
    void rollback(const Mark& m) {
        len_ = m.len;
        depth_ = m.depth;
        if (depth_) first_[depth_ - 1] = m.first;
        truncated_ = true;
    }

    // Closes everything and NUL-terminates. Returns the length (0 if the
    // buffer was unusable).
    size_t finish() {
        if (!cap_) return 0;
        while (depth_) buf_[len_++] = closers_[--depth_];
        buf_[len_] = '\0';
        return len_;
    }
    bool truncated() const { return truncated_; }

private:
    static constexpr uint8_t kMaxDepth = 4;

    // Bytes still usable for content: one byte per open container is kept
    // for its closer and one for the NUL.
    bool room(size_t n) const { return cap_ && len_ + n + depth_ + 1 <= cap_; }
    bool put(char c) {
        if (!room(1)) return false;
        buf_[len_++] = c;
        return true;
    }
    bool puts(const char* s) {
        const size_t n = strlen(s);
        if (!room(n)) return false;
        memcpy(buf_ + len_, s, n);
        len_ += n;
        return true;
    }
    bool escaped(const char* s, size_t max_chars) {
        for (size_t i = 0; s && s[i] && i < max_chars; ++i) {
            const unsigned char c = static_cast<unsigned char>(s[i]);
            if (c == '"' || c == '\\') { if (!put('\\') || !put(static_cast<char>(c))) return false; }
            else if (!put((c >= 0x20 && c < 0x7F) ? static_cast<char>(c) : '?')) return false;
        }
        return true;
    }
    bool separator() {
        if (!depth_) return false;
        if (!first_[depth_ - 1] && !put(',')) return false;
        first_[depth_ - 1] = false;
        return true;
    }
    bool prefix(const char* key) { return separator() && put('"') && escaped(key, 32) && put('"') && put(':'); }
    bool open(char opener, char closer) {
        if (depth_ >= kMaxDepth || !room(2)) return false;   // opener + its closer
        buf_[len_++] = opener;
        closers_[depth_] = closer;
        first_[depth_++] = true;
        return true;
    }
    bool rawField(const char* key, const char* raw) {
        const Mark m = mark();
        if (!prefix(key) || !puts(raw)) return fail(m);
        return true;
    }
    bool fail(const Mark& m) { rollback(m); return false; }

    char* buf_;
    size_t cap_;
    size_t len_ = 0;
    uint8_t depth_ = 0;
    char closers_[kMaxDepth] = {};
    bool first_[kMaxDepth] = {};
    bool truncated_ = false;
};

// ---------------------------------------------------------------------------
// Events (bridge -> host). Each builder returns the JSON length (<= 240).
// ---------------------------------------------------------------------------
inline size_t buildHelloEvent(char* out, size_t cap) {
    JsonWriter w(out, cap);
    w.str("evt", "hello");
    w.str("fw", FW_NAME);
    w.str("version", FW_VERSION);
    w.num("proto", hoplink::PROTOCOL_VERSION);
    w.str("build", FW_BUILD, 24);
    w.str("board", "m5stack-core2");
    return w.finish();
}

inline void writePeer(JsonWriter& w, const LinkInfo& link) {
    char addr[ADDR_TEXT];
    formatAddr(link.peer, addr);
    if (link.peer.valid) w.str("addr", addr);
    if (link.name[0]) w.str("name", link.name, STATUS_NAME_CHARS);
}

// Field order is by importance: with absurdly large counters the tail may be
// omitted rather than exceeding MAX_BRIDGE_JSON.
inline size_t buildStatusEvent(char* out, size_t cap, const LinkInfo& link, const CounterSnapshot& c, uint32_t uptime_ms) {
    JsonWriter w(out, cap);
    w.str("evt", "status");
    w.str("state", linkStateName(link.state));
    if (link.state == LinkState::Connected || link.state == LinkState::Connecting) {
        writePeer(w, link);
    } else if (link.last.valid) {
        char addr[ADDR_TEXT];
        formatAddr(link.last, addr);
        w.str("last", addr);
    }
    if (link.state == LinkState::Connected) {
        if (link.rssi_valid) w.num("rssi", link.rssi);
        w.num("mtu", link.mtu);
        w.fixed("itvl", intervalHundredthsMs(link.itvl), 2);
    }
    w.str("version", FW_VERSION);
    w.flag("auto", link.auto_on);
    w.num("up", uptime_ms / 1000u);
    w.num("tx", c.to_robot);
    w.num("rx", c.from_robot);
    w.num("txdrop", c.to_robot_drop);
    w.num("rxdrop", c.from_robot_drop);
    w.num("derr", c.decode_errors);
    return w.finish();
}

inline size_t buildConnectedEvent(char* out, size_t cap, const LinkInfo& link) {
    JsonWriter w(out, cap);
    w.str("evt", "connected");
    writePeer(w, link);
    if (link.rssi_valid) w.num("rssi", link.rssi);
    w.num("mtu", link.mtu);
    w.fixed("itvl", intervalHundredthsMs(link.itvl), 2);
    return w.finish();
}

inline size_t buildDisconnectedEvent(char* out, size_t cap, int hs_reason, bool local) {
    JsonWriter w(out, cap);
    w.str("evt", "disconnected");
    w.num("reason", reportedReason(hs_reason));
    w.str("msg", disconnectReasonText(hs_reason));
    w.flag("local", local);
    return w.finish();
}

// Builds the scan event with the first `k` devices (plus "more" when k < n).
// `complete` is false if anything had to be omitted.
inline size_t buildScanEventWith(char* out, size_t cap, const ScanEntry* devices, size_t n, size_t k, bool& complete) {
    JsonWriter w(out, cap);
    bool ok = w.str("evt", "scan") && w.beginArray("devices");
    for (size_t i = 0; ok && i < k; ++i) {
        char addr[ADDR_TEXT];
        formatAddr(devices[i].addr, addr);
        ok = w.beginObject() && w.str("addr", addr) && w.str("name", devices[i].name, NAME_CHARS)
            && w.num("rssi", devices[i].rssi) && w.flag("svc", devices[i].service);
        if (ok) w.end();
    }
    if (ok) w.end();
    if (ok && k < n) ok = w.num("more", static_cast<long long>(n - k));
    complete = ok && !w.truncated();
    return w.finish();
}

// Devices (sorted strongest first by the caller): as many as fit in one
// event, and "more":N for the rest.
inline size_t buildScanEvent(char* out, size_t cap, const ScanEntry* devices, size_t n) {
    size_t len = 0;
    for (size_t k = n + 1; k-- > 0;) {
        bool complete = false;
        len = buildScanEventWith(out, cap, devices, n, k, complete);
        if (complete) break;
    }
    return len;
}

// {"evt":"log","msg":...} / {"evt":"error","msg":...}
inline size_t buildMessageEvent(char* out, size_t cap, const char* evt, const char* msg) {
    JsonWriter w(out, cap);
    w.str("evt", evt);
    w.str("msg", msg, 160);
    return w.finish();
}

inline size_t buildStopEvent(char* out, size_t cap, bool sent) {
    JsonWriter w(out, cap);
    w.str("evt", "stop_pressed");
    w.flag("sent", sent);
    return w.finish();
}

// ---------------------------------------------------------------------------
// Commands (host -> bridge)
// ---------------------------------------------------------------------------
enum class CmdKind : uint8_t { Hello, Status, Scan, Connect, Disconnect, Auto, Invalid };

// Raw fields as extracted by the JSON parser. Pointers reference the parser's
// storage and are only valid during dispatch.
struct CommandFields {
    const char* cmd = nullptr;
    bool has_seconds = false, seconds_is_number = false;
    double seconds = 0;
    bool has_addr = false;
    const char* addr = nullptr;      // nullptr if present but not a string
    bool has_enabled = false, enabled_is_bool = false, enabled = false;
};

struct BridgeCommand {
    CmdKind kind = CmdKind::Invalid;
    uint8_t seconds = DEFAULT_SCAN_S;
    bool has_addr = false;
    BleAddr addr;
    bool enabled = false;
    const char* error = nullptr;     // set when kind == Invalid
};

inline BridgeCommand invalidCommand(const char* why) {
    BridgeCommand c;
    c.error = why;
    return c;
}

inline BridgeCommand interpretCommand(const CommandFields& f) {
    if (!f.cmd) return invalidCommand("missing cmd");
    BridgeCommand c;
    if (!strcmp(f.cmd, "hello")) c.kind = CmdKind::Hello;
    else if (!strcmp(f.cmd, "status")) c.kind = CmdKind::Status;
    else if (!strcmp(f.cmd, "scan")) c.kind = CmdKind::Scan;
    else if (!strcmp(f.cmd, "connect")) c.kind = CmdKind::Connect;
    else if (!strcmp(f.cmd, "disconnect")) c.kind = CmdKind::Disconnect;
    else if (!strcmp(f.cmd, "auto")) c.kind = CmdKind::Auto;
    else return invalidCommand("unknown cmd");

    if (c.kind == CmdKind::Scan && f.has_seconds) {
        if (!f.seconds_is_number || !(f.seconds > 0)) return invalidCommand("bad seconds");
        // Whole seconds, rounded up, clamped to 1..MAX_SCAN_S.
        const double s = f.seconds > MAX_SCAN_S ? MAX_SCAN_S : f.seconds;
        uint8_t whole = static_cast<uint8_t>(s);
        if (whole < s) ++whole;
        c.seconds = whole < 1 ? 1 : whole;
    }
    if (c.kind == CmdKind::Connect && f.has_addr) {
        if (!f.addr || !parseAddr(f.addr, c.addr)) return invalidCommand("bad addr");
        c.has_addr = true;
    }
    if (c.kind == CmdKind::Auto) {
        if (!f.has_enabled || !f.enabled_is_bool) return invalidCommand("auto needs enabled:true|false");
        c.enabled = f.enabled;
    }
    return c;
}

}  // namespace bridge
