// Native tests for the Core2 BLE bridge's hardware-independent logic
// (controller/src/*.h). Build and run:
//   clang++ -std=c++17 -Wall -Wextra -Werror -Ilib/hoplink/src -Icontroller/src \
//       tests/test_core2_bridge_native.cpp -o output/test_core2_bridge_native
//   output/test_core2_bridge_native
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "ble_addr.h"
#include "bridge_config.h"
#include "bridge_json.h"
#include "bridge_logic.h"
#include "hoplink.h"
#include "host_link.h"
#include "spsc_ring.h"
#include "status_view.h"

using namespace bridge;

#define CHECK(cond)                                                                   \
    do {                                                                              \
        if (!(cond)) {                                                                \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                             \
        }                                                                             \
    } while (0)

static bool contains(const char* haystack, const char* needle) { return std::strstr(haystack, needle) != nullptr; }

// ---------------------------------------------------------------------------
// Minimal strict JSON validator (objects, arrays, strings, numbers, literals).
// ---------------------------------------------------------------------------
struct JsonCheck {
    const char* p;
    void ws() { while (*p == ' ' || *p == '\n' || *p == '\t' || *p == '\r') ++p; }
    bool lit(const char* s) { const size_t n = std::strlen(s); if (std::strncmp(p, s, n)) return false; p += n; return true; }
    bool str() {
        if (*p++ != '"') return false;
        while (*p && *p != '"') {
            const unsigned char c = static_cast<unsigned char>(*p);
            if (c < 0x20) return false;
            if (c == '\\') {
                ++p;
                if (!std::strchr("\"\\/bfnrtu", *p) || !*p) return false;
            }
            ++p;
        }
        return *p++ == '"';
    }
    bool number() {
        const char* s = p;
        if (*p == '-') ++p;
        if (!(*p >= '0' && *p <= '9')) return false;
        while (*p >= '0' && *p <= '9') ++p;
        if (*p == '.') { ++p; if (!(*p >= '0' && *p <= '9')) return false; while (*p >= '0' && *p <= '9') ++p; }
        return p > s;
    }
    bool value(int depth) {
        ws();
        if (depth > 8) return false;
        if (*p == '{') {
            ++p; ws();
            if (*p == '}') { ++p; return true; }
            for (;;) {
                ws();
                if (!str()) return false;
                ws();
                if (*p++ != ':') return false;
                if (!value(depth + 1)) return false;
                ws();
                if (*p == ',') { ++p; continue; }
                return *p++ == '}';
            }
        }
        if (*p == '[') {
            ++p; ws();
            if (*p == ']') { ++p; return true; }
            for (;;) {
                if (!value(depth + 1)) return false;
                ws();
                if (*p == ',') { ++p; continue; }
                return *p++ == ']';
            }
        }
        if (*p == '"') return str();
        if (*p == 't') return lit("true");
        if (*p == 'f') return lit("false");
        if (*p == 'n') return lit("null");
        return number();
    }
};

static bool validJson(const char* s) {
    JsonCheck c{s};
    if (!c.value(0)) return false;
    c.ws();
    return *c.p == '\0';
}

static void checkEvent(const char* json, size_t len) {
    CHECK(len == std::strlen(json));
    CHECK(len > 0 && len <= hoplink::MAX_BRIDGE_JSON);
    if (!validJson(json)) std::fprintf(stderr, "invalid JSON: %s\n", json);
    CHECK(validJson(json));
}

// ---------------------------------------------------------------------------
static void testAddresses() {
    BleAddr a;
    CHECK(parseAddr("aa:BB:0c:dd:ee:f1", a) && a.valid);
    CHECK(a.b[0] == 0xAA && a.b[1] == 0xBB && a.b[2] == 0x0C && a.b[5] == 0xF1);
    char text[ADDR_TEXT];
    formatAddr(a, text);
    CHECK(!std::strcmp(text, "aa:bb:0c:dd:ee:f1"));
    BleAddr b;
    CHECK(parseAddr("AA-BB-0C-DD-EE-F1", b) && sameAddr(a, b));
    b.type = 1;
    CHECK(sameAddr(a, b));   // type is not part of identity
    const char* bad[] = {"", "aa:bb:cc:dd:ee", "aa:bb:cc:dd:ee:ff:", "aa:bb:cc:dd:ee:fg", "aabbccddeeff",
                         "aa:bb:cc:dd:ee:f", "aa;bb:cc:dd:ee:ff", "aa:bb:cc:dd:ee:ff0"};
    for (const char* s : bad) { BleAddr x; CHECK(!parseAddr(s, x) && !x.valid); }
    CHECK(!parseAddr(nullptr, b));
    BleAddr invalid;
    formatAddr(invalid, text);
    CHECK(text[0] == '\0');
    CHECK(!sameAddr(invalid, invalid));
}

static void testJsonWriter() {
    char buf[hoplink::MAX_BRIDGE_JSON + 1];
    {
        JsonWriter w(buf, sizeof buf);
        CHECK(w.str("evt", "log") && w.num("n", -42) && w.flag("ok", true) && w.fixed("f", -5, 1) && w.fixed("g", 750, 2));
        const size_t n = w.finish();
        checkEvent(buf, n);
        CHECK(!std::strcmp(buf, "{\"evt\":\"log\",\"n\":-42,\"ok\":true,\"f\":-0.5,\"g\":7.50}"));
        CHECK(!w.truncated());
    }
    {
        JsonWriter w(buf, sizeof buf);
        w.str("msg", "a\"b\\c\n\x01\xff");
        const size_t n = w.finish();
        checkEvent(buf, n);
        CHECK(!std::strcmp(buf, "{\"msg\":\"a\\\"b\\\\c???\"}"));
    }
    {
        // Overflow: fields are dropped whole, the result stays valid and bounded.
        JsonWriter w(buf, sizeof buf);
        std::string big(100, 'x');
        int accepted = 0;
        for (int i = 0; i < 10; ++i) accepted += w.str("k", big.c_str(), 200) ? 1 : 0;
        CHECK(w.num("tail", 1) || true);
        const size_t n = w.finish();
        checkEvent(buf, n);
        CHECK(accepted == 2 && w.truncated());
    }
    {
        // Nested arrays with rollback of a partial element.
        JsonWriter w(buf, sizeof buf);
        CHECK(w.str("evt", "scan") && w.beginArray("devices"));
        int elements = 0;
        for (int i = 0; i < 20; ++i) {
            const JsonWriter::Mark m = w.mark();
            if (!(w.beginObject() && w.str("addr", "aa:bb:cc:dd:ee:ff") && w.str("name", "Hopscotch") && w.num("rssi", -60))) {
                w.rollback(m);
                break;
            }
            w.end();
            ++elements;
        }
        w.end();
        const size_t n = w.finish();
        checkEvent(buf, n);
        CHECK(elements >= 3 && elements < 20);
    }
    {
        // A tiny buffer never overflows.
        char small[8];
        JsonWriter w(small, sizeof small);
        CHECK(!w.str("evt", "status"));
        const size_t n = w.finish();
        CHECK(n == 2 && !std::strcmp(small, "{}"));
        char tiny[2];
        JsonWriter t(tiny, sizeof tiny);
        CHECK(t.finish() == 0);
    }
    {
        // Depth limit.
        JsonWriter w(buf, sizeof buf);
        CHECK(w.beginArray("a") && w.beginObject() && w.beginArray("b"));
        CHECK(!w.beginObject());
        const size_t n = w.finish();
        checkEvent(buf, n);
    }
}

static LinkInfo connectedLink() {
    LinkInfo l;
    l.state = LinkState::Connected;
    CHECK(parseAddr("f4:12:fa:00:5c:01", l.peer));
    hoplink::copyText(l.name, sizeof l.name, "Hopscotch");
    l.rssi = -61;
    l.rssi_valid = true;
    l.mtu = 247;
    l.itvl = 6;
    return l;
}

static void testEvents() {
    char buf[hoplink::MAX_BRIDGE_JSON + 1];
    size_t n = buildHelloEvent(buf, sizeof buf);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"evt\":\"hello\"") && contains(buf, "\"proto\":1") && contains(buf, "\"version\":\"1.0.0\"")
          && contains(buf, "\"fw\":\"hopscotch-core2-bridge\""));

    LinkInfo l = connectedLink();
    CounterSnapshot c;
    c.to_robot = 123456; c.from_robot = 7654321; c.decode_errors = 3;
    n = buildStatusEvent(buf, sizeof buf, l, c, 3723000);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"state\":\"connected\"") && contains(buf, "\"addr\":\"f4:12:fa:00:5c:01\"")
          && contains(buf, "\"name\":\"Hopscotch\"") && contains(buf, "\"rssi\":-61") && contains(buf, "\"mtu\":247")
          && contains(buf, "\"itvl\":7.50") && contains(buf, "\"up\":3723") && contains(buf, "\"tx\":123456")
          && contains(buf, "\"rx\":7654321") && contains(buf, "\"derr\":3") && contains(buf, "\"auto\":true"));

    // Worst case: longest name, 7-digit counters still fit completely.
    hoplink::copyText(l.name, sizeof l.name, "Hopscotch-ABCDEF");
    l.itvl = 3200;   // 4 s
    l.rssi = -127;
    c.to_robot = c.from_robot = c.to_robot_drop = c.from_robot_drop = c.decode_errors = 9999999;
    n = buildStatusEvent(buf, sizeof buf, l, c, 9999999u * 1000u % 4294967295u);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"derr\":9999999"));
    // Absurd counters: tail fields may be omitted but the JSON stays valid.
    c.to_robot = c.from_robot = c.to_robot_drop = c.from_robot_drop = c.decode_errors = 4294967295u;
    n = buildStatusEvent(buf, sizeof buf, l, c, 4294967295u);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"state\":\"connected\"") && contains(buf, "\"version\""));

    LinkInfo idle;
    CHECK(parseAddr("f4:12:fa:00:5c:01", idle.last));
    idle.auto_on = false;
    n = buildStatusEvent(buf, sizeof buf, idle, CounterSnapshot{}, 0);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"state\":\"idle\"") && contains(buf, "\"last\":\"f4:12:fa:00:5c:01\"") && !contains(buf, "\"addr\"")
          && contains(buf, "\"auto\":false") && !contains(buf, "mtu"));

    l = connectedLink();
    n = buildConnectedEvent(buf, sizeof buf, l);
    checkEvent(buf, n);
    CHECK(!std::strcmp(buf, "{\"evt\":\"connected\",\"addr\":\"f4:12:fa:00:5c:01\",\"name\":\"Hopscotch\",\"rssi\":-61,\"mtu\":247,\"itvl\":7.50}"));

    n = buildDisconnectedEvent(buf, sizeof buf, 0x208, false);
    checkEvent(buf, n);
    CHECK(!std::strcmp(buf, "{\"evt\":\"disconnected\",\"reason\":8,\"msg\":\"supervision timeout\",\"local\":false}"));
    n = buildDisconnectedEvent(buf, sizeof buf, 13, true);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"reason\":13") && contains(buf, "host timeout") && contains(buf, "\"local\":true"));

    ScanEntry devices[SCAN_TABLE_SIZE];
    n = buildScanEvent(buf, sizeof buf, devices, 0);
    checkEvent(buf, n);
    CHECK(!std::strcmp(buf, "{\"evt\":\"scan\",\"devices\":[]}"));
    for (size_t i = 0; i < SCAN_TABLE_SIZE; ++i) {
        char text[ADDR_TEXT];
        std::snprintf(text, sizeof text, "f4:12:fa:00:5c:%02x", static_cast<unsigned>(i));
        CHECK(parseAddr(text, devices[i].addr));
        hoplink::copyText(devices[i].name, sizeof devices[i].name, "Hopscotch-ABCDEF");
        devices[i].rssi = static_cast<int8_t>(-40 - static_cast<int>(i));
        devices[i].service = true;
    }
    n = buildScanEvent(buf, sizeof buf, devices, 1);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"rssi\":-40") && contains(buf, "\"svc\":true") && !contains(buf, "more"));
    n = buildScanEvent(buf, sizeof buf, devices, SCAN_TABLE_SIZE);
    checkEvent(buf, n);
    CHECK(contains(buf, "\"more\":") && contains(buf, "f4:12:fa:00:5c:00") && !contains(buf, "f4:12:fa:00:5c:07"));

    std::string longMsg(400, 'm');
    n = buildMessageEvent(buf, sizeof buf, "log", longMsg.c_str());
    checkEvent(buf, n);
    CHECK(contains(buf, "\"evt\":\"log\""));
    n = buildMessageEvent(buf, sizeof buf, "error", "not connected");
    checkEvent(buf, n);
    CHECK(!std::strcmp(buf, "{\"evt\":\"error\",\"msg\":\"not connected\"}"));
    n = buildStopEvent(buf, sizeof buf, true);
    checkEvent(buf, n);
    CHECK(!std::strcmp(buf, "{\"evt\":\"stop_pressed\",\"sent\":true}"));
}

static CommandFields cmd(const char* name) { CommandFields f; f.cmd = name; return f; }

static void testCommands() {
    CHECK(interpretCommand(cmd("hello")).kind == CmdKind::Hello);
    CHECK(interpretCommand(cmd("status")).kind == CmdKind::Status);
    CHECK(interpretCommand(cmd("disconnect")).kind == CmdKind::Disconnect);
    BridgeCommand c = interpretCommand(CommandFields{});
    CHECK(c.kind == CmdKind::Invalid && !std::strcmp(c.error, "missing cmd"));
    c = interpretCommand(cmd("reboot"));
    CHECK(c.kind == CmdKind::Invalid && !std::strcmp(c.error, "unknown cmd"));

    c = interpretCommand(cmd("scan"));
    CHECK(c.kind == CmdKind::Scan && c.seconds == DEFAULT_SCAN_S);
    CommandFields f = cmd("scan");
    f.has_seconds = f.seconds_is_number = true;
    f.seconds = 2.2;
    CHECK(interpretCommand(f).seconds == 3);
    f.seconds = 0.1;
    CHECK(interpretCommand(f).seconds == 1);
    f.seconds = 1000;
    CHECK(interpretCommand(f).seconds == MAX_SCAN_S);
    f.seconds = 0;
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);
    f.seconds = -3;
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);
    f.seconds_is_number = false;
    f.seconds = 4;
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);

    c = interpretCommand(cmd("connect"));
    CHECK(c.kind == CmdKind::Connect && !c.has_addr);
    f = cmd("connect");
    f.has_addr = true;
    f.addr = "F4:12:FA:00:5C:01";
    c = interpretCommand(f);
    CHECK(c.kind == CmdKind::Connect && c.has_addr && c.addr.b[0] == 0xF4 && c.addr.b[5] == 0x01);
    f.addr = "nope";
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);
    f.addr = nullptr;   // present but not a string
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);

    f = cmd("auto");
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);
    f.has_enabled = true;
    CHECK(interpretCommand(f).kind == CmdKind::Invalid);   // not a bool
    f.enabled_is_bool = true;
    f.enabled = false;
    c = interpretCommand(f);
    CHECK(c.kind == CmdKind::Auto && !c.enabled);
    f.enabled = true;
    CHECK(interpretCommand(f).enabled);
}

static FrameQueue<NOTIFY_QUEUE_FRAMES> g_frames;   // large: keep off the stack
static EventQueue<EVENT_QUEUE_DEPTH> g_events;

static void testRings() {
    FrameQueue<8> q;
    uint8_t frame[hoplink::MAX_FRAME];
    for (size_t i = 0; i < sizeof frame; ++i) frame[i] = static_cast<uint8_t>(i);
    CHECK(q.empty() && q.front() == nullptr);
    CHECK(!q.push(frame, hoplink::MAX_FRAME + 1));
    for (int i = 0; i < 8; ++i) { frame[1] = static_cast<uint8_t>(i); CHECK(q.push(frame, 10 + i)); }
    CHECK(q.size() == 8 && !q.push(frame, 5) && q.dropped() == 1);
    for (int i = 0; i < 8; ++i) {
        const FrameSlot* s = q.front();
        CHECK(s && s->len == 10 + i && s->data[1] == i && s->data[2] == 2);
        q.pop();
    }
    CHECK(q.empty() && q.pushed() == 8 && q.popped() == 8);
    // Many laps around the ring keep FIFO order.
    uint32_t next_in = 0, next_out = 0;
    std::mt19937 rng(7);
    for (int step = 0; step < 100000; ++step) {
        if (rng() % 2) {
            uint8_t f[4];
            std::memcpy(f, &next_in, 4);
            if (q.push(f, 4)) ++next_in;
        } else if (const FrameSlot* s = q.front()) {
            uint32_t v;
            std::memcpy(&v, s->data, 4);
            CHECK(v == next_out);
            ++next_out;
            q.pop();
        }
    }
    CHECK(next_in - next_out == q.size());
    q.clear();
    CHECK(q.empty() && q.popped() == q.pushed());

    EventQueue<4> e;
    CHECK(!e.push("", 0, 0));
    std::string big(hoplink::MAX_BRIDGE_JSON + 1, 'x');
    CHECK(!e.push(big.c_str(), big.size(), 0));
    CHECK(e.push("{}", 2, 5));
    CHECK(e.front() && e.front()->after == 5 && !std::strcmp(e.front()->json, "{}"));
    CHECK(counterReached(5, 5) && counterReached(6, 5) && !counterReached(4, 5));
    CHECK(counterReached(3, 0xFFFFFFFEu) && !counterReached(0xFFFFFFFEu, 3));
}

static void testTimersAndPolicies() {
    RateMeter r;
    r.update(1000, 100);
    CHECK(r.rate() == 0);
    r.update(1500, 150);
    CHECK(r.rate() == 0);   // window not complete
    r.update(2000, 300);
    CHECK(r.rate() == 200);
    r.update(4000, 400);
    CHECK(r.rate() == 50);
    RateMeter wrap;
    wrap.update(0xFFFFFF00u, 0xFFFFFFF0u);
    wrap.update(0xFFFFFF00u + 1000u, 0xFFFFFFF0u + 20u);
    CHECK(wrap.rate() == 20);

    Backoff b;
    const uint32_t expected[] = {250, 500, 1000, 2000, 4000, 8000, 8000};
    for (uint32_t e : expected) CHECK(b.next() == e);
    b.connectionEnded(STABLE_CONNECTION_MS - 1);
    CHECK(b.peek() == 8000);
    b.connectionEnded(STABLE_CONNECTION_MS);
    CHECK(b.next() == 250);
    b.reset();
    CHECK(b.peek() == 250);

    RateLimiter lim(1000);
    CHECK(lim.allow(5000) && !lim.allow(5100) && !lim.allow(5999) && lim.allow(6000) && lim.suppressed() == 2);
    RateLimiter first(1000);
    CHECK(first.allow(0));

    HostActivity h;
    CHECK(!h.active(0));
    h.touch(100);
    CHECK(h.active(100) && h.active(2099) && !h.active(2100));

    // StatusPoller: connected, nobody streams -> 2 Hz polls; our replies keep it polling.
    StatusPoller p;
    CHECK(!p.due(0, false));
    p.onConnected(10000);
    CHECK(!p.due(10000, true) && !p.due(10199, true) && p.due(10200, true));
    uint32_t now = 10200, polls = 0;
    for (; now < 15200; now += 10) {
        if (p.due(now, true)) { p.onPollSent(now); ++polls; }
        if (polls && now % 500 == 250) p.onStatusFrame(now);   // reply ~50 ms after each poll
    }
    CHECK(polls == 10);
    CHECK(p.polling(now));
    // Host starts 5 Hz streaming: polling stops while it continues.
    uint32_t extra = 0;
    const uint32_t stream_start = now;
    for (; now < stream_start + 3000; now += 10) {
        if ((now - stream_start) % 200 == 0) p.onStatusFrame(now);
        if (p.due(now, true)) { p.onPollSent(now); ++extra; }
    }
    CHECK(extra <= 1);
    CHECK(!p.polling(now));
    // Stream stops: polling resumes once it has been silent for STATUS_STALE_MS.
    const uint32_t last = now - 200;
    CHECK(!p.due(last + STATUS_STALE_MS - 1, true) && p.due(last + STATUS_STALE_MS, true));
    CHECK(!p.due(last + STATUS_STALE_MS, false));
}

static ScanEntry entry(const char* addr, int rssi, const char* name = "Hopscotch") {
    ScanEntry e;
    CHECK(parseAddr(addr, e.addr));
    e.rssi = static_cast<int8_t>(rssi);
    hoplink::copyText(e.name, sizeof e.name, name);
    return e;
}

static void testScanTable() {
    ScanTable<3> t;
    CHECK(t.strongest() == nullptr);
    t.add(entry("00:00:00:00:00:01", -70));
    t.add(entry("00:00:00:00:00:02", -50));
    t.add(entry("00:00:00:00:00:01", -40));   // duplicate updates in place
    CHECK(t.size() == 2 && t.strongest()->addr.b[5] == 1 && t.strongest()->rssi == -40);
    t.add(entry("00:00:00:00:00:03", -90));
    t.add(entry("00:00:00:00:00:04", -95));   // weaker than everything: ignored when full
    CHECK(t.size() == 3);
    BleAddr a4;
    CHECK(parseAddr("00:00:00:00:00:04", a4) && t.find(a4) == nullptr);
    t.add(entry("00:00:00:00:00:05", -60));   // replaces the weakest (-90)
    BleAddr a3, a5;
    CHECK(parseAddr("00:00:00:00:00:03", a3) && parseAddr("00:00:00:00:00:05", a5));
    CHECK(t.find(a3) == nullptr && t.find(a5) != nullptr);
    ScanEntry sorted[3];
    CHECK(t.sorted(sorted, 3) == 3);
    CHECK(sorted[0].rssi == -40 && sorted[1].rssi == -50 && sorted[2].rssi == -60);
    CHECK(t.sorted(sorted, 1) == 1 && sorted[0].rssi == -40);
    ScanEntry invalid;
    t.add(invalid);
    CHECK(t.size() == 3);
    t.clear();
    CHECK(t.size() == 0);

    CHECK(robotName("Hopscotch") && robotName("Hopscotch-2") && !robotName("hopscotch") && !robotName("Hop") && !robotName(nullptr));
    char name[8];
    const char raw[] = {'H', 'i', '\x01', '\xC3', 'x', 'y', 'z', 'w', 'q'};
    sanitizeName(name, sizeof name, raw, sizeof raw);
    CHECK(!std::strcmp(name, "Hi??xyz"));
    sanitizeName(name, sizeof name, "ab\0cd", 5);
    CHECK(!std::strcmp(name, "ab"));

    CHECK(reportedReason(0x213) == 0x13 && !std::strcmp(disconnectReasonText(0x213), "remote terminated"));
    CHECK(!std::strcmp(disconnectReasonText(0x23E), "failed to establish"));
    CHECK(!std::strcmp(disconnectReasonText(0x2FE), "controller reason"));
    CHECK(reportedReason(7) == 7 && !std::strcmp(disconnectReasonText(7), "not connected"));
}

static size_t statusFrame(uint8_t* out, size_t cap, uint16_t flags, float tilt) {
    hoplink::Status st{};
    st.uptime_ms = 125000;
    st.flags = flags;
    st.rc_source = static_cast<uint8_t>(hoplink::RcSource::Link);
    st.balance_state = 2;
    st.lq = 100;
    st.tilt = tilt;
    st.voltage = 24.36f;
    for (int i = 0; i < 6; ++i) st.motors[i].vel = 0.5f * static_cast<float>(i) - 1.0f;
    hoplink::copyText(st.state_name, sizeof st.state_name, "balancing");
    hoplink::copyText(st.end_reason, sizeof st.end_reason, "none");
    return hoplink::buildFrame(out, cap, hoplink::Type::Status, 9, &st, sizeof st);
}

static void checkLines(const UiLine (&lines)[UI_LINES]) {
    for (const UiLine& l : lines) CHECK(std::strlen(l.text) <= UI_COLS);
}

static void testStatusView() {
    uint8_t frame[hoplink::MAX_FRAME];
    const size_t n = statusFrame(frame, sizeof frame, hoplink::ST_DRIVE_ARMED | hoplink::ST_RADIO_LINK_UP | hoplink::ST_RC_LINK_UP, -1.26f);
    CHECK(n == 2 + sizeof(hoplink::Status));
    RobotView v;
    CHECK(decodeStatusFrame(frame, n, 5000, v));
    CHECK(v.valid && v.received_ms == 5000 && v.robot_uptime_ms == 125000 && v.balance_state == 2);
    CHECK(v.wheel_vel[0] == -1.0f && v.wheel_vel[3] == 0.5f && !std::strcmp(v.state_name, "balancing"));
    // Truncated payloads that still reach the motor array decode; shorter ones do not.
    CHECK(decodeStatusFrame(frame, 2 + offsetof(hoplink::Status, channels), 1, v));
    CHECK(!decodeStatusFrame(frame, 2 + offsetof(hoplink::Status, channels) - 1, 1, v));
    frame[0] = static_cast<uint8_t>(hoplink::Type::Pong);
    CHECK(!decodeStatusFrame(frame, n, 1, v));
    CHECK(!decodeStatusFrame(frame, 1, 1, v));

    char t[12];
    formatSigned1(t, sizeof t, -0.04f);
    CHECK(!std::strcmp(t, "+0.0"));
    formatSigned1(t, sizeof t, -1.26f);
    CHECK(!std::strcmp(t, "-1.3"));
    formatSigned1(t, sizeof t, 1e9f);
    CHECK(!std::strcmp(t, "+9999.9"));
    formatDuration(t, sizeof t, 3723000);
    CHECK(!std::strcmp(t, "1h02m"));
    formatDuration(t, sizeof t, 4294967295u);
    CHECK(std::strlen(t) < sizeof t);

    UiModel m;
    m.now_ms = 6000;
    m.link = connectedLink();
    m.host_active = true;
    m.to_robot_rate = 50;
    m.from_robot_rate = 214;
    frame[0] = static_cast<uint8_t>(hoplink::Type::Status);
    CHECK(decodeStatusFrame(frame, n, 5800, m.robot));
    UiLine lines[UI_LINES];
    formatMainPage(m, lines);
    checkLines(lines);
    CHECK(contains(lines[0].text, "host:ON") && lines[0].tone == Tone::Title);
    CHECK(contains(lines[1].text, "CONNECTED") && contains(lines[1].text, "Hopscotch") && lines[1].tone == Tone::Good);
    CHECK(contains(lines[2].text, "f4:12:fa:00:5c:01") && contains(lines[2].text, "rssi -61"));
    CHECK(contains(lines[3].text, "mtu 247") && contains(lines[3].text, "7.50 ms"));
    CHECK(contains(lines[4].text, "50/s") && contains(lines[4].text, "214/s"));
    CHECK(contains(lines[6].text, "DRIVE ARMED") && contains(lines[6].text, "ARMS safe") && contains(lines[6].text, "LINK")
          && lines[6].tone == Tone::Bad);
    CHECK(contains(lines[7].text, "balancing") && contains(lines[7].text, "-1.3"));
    CHECK(contains(lines[8].text, "24.4V") && contains(lines[8].text, "radio up"));
    CHECK(contains(lines[9].text, "FL+0.5") && contains(lines[9].text, "FR-1.0"));

    m.now_ms = 9000;   // 3.2 s since the last Status
    formatMainPage(m, lines);
    checkLines(lines);
    CHECK(contains(lines[7].text, "STALE") && lines[6].tone == Tone::Dim);

    m.link.state = LinkState::Idle;
    m.link.last = m.link.peer;
    m.link.peer = BleAddr{};
    m.link.retry_in_ms = 2500;
    m.host_active = false;
    formatMainPage(m, lines);
    checkLines(lines);
    CHECK(contains(lines[0].text, "host:--") && contains(lines[1].text, "IDLE") && contains(lines[1].text, "retry 2.5s"));
    CHECK(contains(lines[2].text, "last f4:12:fa:00:5c:01") && contains(lines[6].text, "not connected"));

    m.link.auto_on = false;
    m.link.disconnects = 2;
    m.link.last_reason = 0x208;
    formatDetailsPage(m, lines);
    checkLines(lines);
    CHECK(contains(lines[1].text, "build") && contains(lines[7].text, "supervision timeout") && contains(lines[8].text, "OFF"));
    LinkInfo empty;
    m.link = empty;
    formatMainPage(m, lines);
    checkLines(lines);
    CHECK(contains(lines[2].text, "no robot remembered"));
}

// ---------------------------------------------------------------------------
// End-to-end host <-> bridge path with a simulated UART.
// ---------------------------------------------------------------------------
struct SimPort final : SerialPort {
    std::vector<uint8_t> input;   // host -> bridge bytes
    size_t input_pos = 0;
    size_t read_chunk = 64;
    size_t capacity = SERIAL_TX_BUFFER;
    bool stalled = false;
    std::deque<uint8_t> tx;       // written by the bridge, not yet on the wire
    size_t write_calls = 0;

    size_t read(uint8_t* buf, size_t cap) override {
        size_t n = input.size() - input_pos;
        if (n > cap) n = cap;
        if (n > read_chunk) n = read_chunk;
        std::memcpy(buf, input.data() + input_pos, n);
        input_pos += n;
        return n;
    }
    size_t writable() override { return stalled ? 0 : capacity - tx.size(); }
    size_t write(const uint8_t* data, size_t len) override {
        CHECK(len <= writable());   // the bridge must never over-commit (that would block)
        tx.insert(tx.end(), data, data + len);
        ++write_calls;
        return len;
    }
};

struct HostSide {
    hoplink::PacketDecoder decoder;
    std::vector<std::vector<uint8_t>> frames;
    std::vector<std::string> events;
    std::vector<int> order;   // 0 = frame, 1 = event (arrival order)

    void drain(SimPort& port, size_t bytes) {
        while (bytes-- && !port.tx.empty()) {
            const uint8_t b = port.tx.front();
            port.tx.pop_front();
            if (!decoder.feed(b)) continue;
            if (decoder.chan() == hoplink::CHAN_LINK) {
                frames.emplace_back(decoder.body(), decoder.body() + decoder.length());
                order.push_back(0);
            } else {
                events.emplace_back(reinterpret_cast<const char*>(decoder.body()), decoder.length());
                order.push_back(1);
            }
        }
    }
};

static void appendPacket(std::vector<uint8_t>& out, uint8_t chan, const uint8_t* body, size_t len) {
    uint8_t wire[hoplink::MAX_PACKET_WIRE];
    const size_t n = hoplink::encodePacket(chan, body, len, wire, sizeof wire);
    CHECK(n > 0);
    out.insert(out.end(), wire, wire + n);
}

static std::vector<uint8_t> maxFrame(uint32_t index, std::mt19937& rng) {
    std::vector<uint8_t> f(hoplink::MAX_FRAME);
    f[0] = static_cast<uint8_t>(hoplink::Type::OtaData);
    f[1] = static_cast<uint8_t>(index);
    std::memcpy(f.data() + 2, &index, 4);
    for (size_t i = 6; i < f.size(); ++i) f[i] = static_cast<uint8_t>(rng() % 4 == 0 ? 0 : rng());   // plenty of zeros for COBS
    return f;
}

// "Robot" that echoes every forwarded frame back as a notification, and acks
// bridge commands with an ordered event, like the firmware's dispatch.
struct LoopbackHandler final : HostRxHandler {
    FrameQueue<NOTIFY_QUEUE_FRAMES>& notify;
    EventQueue<EVENT_QUEUE_DEPTH>& events;
    std::vector<std::vector<uint8_t>> to_robot;
    std::vector<std::string> commands;
    LoopbackHandler(FrameQueue<NOTIFY_QUEUE_FRAMES>& n, EventQueue<EVENT_QUEUE_DEPTH>& e) : notify(n), events(e) {}
    void onLinkFrame(const uint8_t* f, size_t len) override {
        to_robot.emplace_back(f, f + len);
        CHECK(notify.push(f, len));
    }
    void onBridgeJson(const char* json, size_t len) override {
        CHECK(std::strlen(json) == len);
        commands.emplace_back(json, len);
        char buf[hoplink::MAX_BRIDGE_JSON + 1];
        const size_t n = buildMessageEvent(buf, sizeof buf, "log", json);
        CHECK(events.push(buf, n, notify.pushed()));
    }
};

struct StatusCounter final : FrameObserver {
    size_t seen = 0;
    void onFrameToHost(const uint8_t*, size_t) override { ++seen; }
};

static void testHostLoopback() {
    std::mt19937 rng(12345);
    std::vector<std::vector<uint8_t>> sent;
    SimPort port;
    size_t corrupted = 0, json_packets = 0;
    for (uint32_t i = 0; i < 500; ++i) {
        sent.push_back(maxFrame(i, rng));
        appendPacket(port.input, hoplink::CHAN_LINK, sent.back().data(), sent.back().size());
        if (i % 50 == 25) {
            char json[64];
            const int n = std::snprintf(json, sizeof json, "{\"cmd\":\"status\",\"i\":%u}", static_cast<unsigned>(i));
            appendPacket(port.input, hoplink::CHAN_BRIDGE, reinterpret_cast<const uint8_t*>(json), static_cast<size_t>(n));
            ++json_packets;
        }
        if (i % 40 == 7) {
            // Corruptions, each costing exactly one decode error:
            std::vector<uint8_t> bad;
            appendPacket(bad, hoplink::CHAN_LINK, sent.back().data(), sent.back().size());
            switch ((i / 40) % 5) {
                case 0: {   // flipped payload byte -> CRC failure
                    uint8_t& b = bad[bad.size() / 2];
                    b = static_cast<uint8_t>(b ^ 0x5A) ? static_cast<uint8_t>(b ^ 0x5A) : static_cast<uint8_t>(b ^ 0x33);
                    break;
                }
                case 1:     // truncated packet
                    bad.resize(bad.size() / 2);
                    bad.push_back(0);
                    break;
                case 2:     // oversized garbage run
                    bad.assign(600, 0x41);
                    bad.push_back(0);
                    break;
                case 3: {   // valid packet on an unknown channel
                    bad.clear();
                    appendPacket(bad, 0x07, sent.back().data(), 10);
                    break;
                }
                default: {  // link frame too short to carry a header
                    bad.clear();
                    const uint8_t one = 0x10;
                    appendPacket(bad, hoplink::CHAN_LINK, &one, 1);
                    break;
                }
            }
            port.input.insert(port.input.end(), bad.begin(), bad.end());
            ++corrupted;
        }
        if (i % 97 == 0) port.input.push_back(0);   // idle delimiters are harmless
    }
    // A bridge JSON body of exactly MAX_BRIDGE_JSON is accepted; one byte more is rejected.
    std::string max_json = "{\"cmd\":\"hello\",\"pad\":\"" + std::string(hoplink::MAX_BRIDGE_JSON - 24, 'p') + "\"}";
    CHECK(max_json.size() == hoplink::MAX_BRIDGE_JSON);
    appendPacket(port.input, hoplink::CHAN_BRIDGE, reinterpret_cast<const uint8_t*>(max_json.data()), max_json.size());
    ++json_packets;
    std::string too_long = max_json + " ";
    appendPacket(port.input, hoplink::CHAN_BRIDGE, reinterpret_cast<const uint8_t*>(too_long.data()), too_long.size());
    ++corrupted;

    static FrameQueue<NOTIFY_QUEUE_FRAMES> notify;
    static EventQueue<EVENT_QUEUE_DEPTH> events;
    LoopbackHandler handler(notify, events);
    HostRx rx;
    HostTx tx;
    HostSide host;
    StatusCounter observer;
    uint8_t buf[SERIAL_READ_CHUNK];
    // Each tick ~1 ms: host bytes arrive in random-size chunks averaging a
    // little under line rate, and the UART puts ~92 bytes (921600 baud) of
    // echoed frames back on the wire.
    for (int tick = 0; tick < 200000; ++tick) {
        port.read_chunk = 1 + rng() % 150;
        const size_t n = port.read(buf, sizeof buf);
        rx.feed(buf, n, handler);
        pumpOutbound(notify, events, tx, port, &observer);
        host.drain(port, 92);
        if (port.input_pos == port.input.size() && notify.empty() && events.empty() && port.tx.empty()) break;
    }
    CHECK(port.input_pos == port.input.size() && notify.empty() && events.empty() && port.tx.empty());
    CHECK(rx.errors() == corrupted);
    CHECK(rx.packets() == sent.size() + json_packets);
    CHECK(handler.to_robot.size() == sent.size() && handler.commands.size() == json_packets);
    for (size_t i = 0; i < sent.size(); ++i) CHECK(handler.to_robot[i] == sent[i]);
    CHECK(notify.dropped() == 0 && events.dropped() == 0);
    CHECK(host.decoder.errors() == 0);
    CHECK(host.frames.size() == sent.size() && observer.seen == sent.size());
    for (size_t i = 0; i < sent.size(); ++i) CHECK(host.frames[i] == sent[i]);
    CHECK(host.events.size() == json_packets);
    for (const std::string& e : host.events) {
        CHECK(e.size() <= hoplink::MAX_BRIDGE_JSON && validJson(e.c_str()) && contains(e.c_str(), "\"evt\":\"log\""));
    }
    // Each ack follows the echo of every frame sent before its command.
    size_t frames_before = 0, ack = 0;
    for (int kind : host.order) {
        if (kind == 0) { ++frames_before; continue; }
        if (ack < json_packets - 1) CHECK(frames_before == 25 + 50 * ack + 1);
        ++ack;
    }
}

static void testStalledHostAndBursts() {
    std::mt19937 rng(99);
    // 1) Burst of 500 max-size notifications while the host is stalled: the
    //    queue keeps the first 128, counts the rest, and nothing blocks.
    static FrameQueue<NOTIFY_QUEUE_FRAMES> q;
    static EventQueue<EVENT_QUEUE_DEPTH> ev;
    SimPort port;
    port.stalled = true;
    HostTx tx;
    std::vector<std::vector<uint8_t>> frames;
    uint32_t accepted = 0;
    for (uint32_t i = 0; i < 500; ++i) {
        frames.push_back(maxFrame(i, rng));
        if (q.push(frames.back().data(), frames.back().size())) ++accepted;
        CHECK(pumpOutbound(q, ev, tx, port, nullptr) == 0);
    }
    CHECK(accepted == NOTIFY_QUEUE_FRAMES && q.dropped() == 500 - NOTIFY_QUEUE_FRAMES);
    CHECK(port.write_calls == 0);
    // An event queued behind the backlog waits for it.
    char json[64];
    size_t n = buildMessageEvent(json, sizeof json, "log", "after backlog");
    CHECK(ev.push(json, n, q.pushed()));
    port.stalled = false;
    HostSide host;
    while (!q.empty() || !ev.empty() || !port.tx.empty()) {
        pumpOutbound(q, ev, tx, port, nullptr);
        host.drain(port, 92);
    }
    CHECK(host.decoder.errors() == 0 && host.frames.size() == NOTIFY_QUEUE_FRAMES && host.events.size() == 1);
    for (size_t i = 0; i < NOTIFY_QUEUE_FRAMES; ++i) CHECK(host.frames[i] == frames[i]);
    CHECK(host.order.back() == 1);

    // 2) Producer faster than the wire (50 Hz live samples + 40 KB/s log is
    //    ~215 frames/s; here 500 frames/s vs ~370/s of wire capacity): frames
    //    are dropped whole at the queue, never torn on the wire, and the ones
    //    delivered stay in order.
    q.clear();
    SimPort slow;
    HostSide host2;
    const uint32_t drops_before = q.dropped();
    for (uint32_t i = 0; i < 500; ++i) {
        frames[i] = maxFrame(i, rng);
        q.push(frames[i].data(), frames[i].size());
        for (int ms = 0; ms < 2; ++ms) {
            pumpOutbound(q, ev, tx, slow, nullptr);
            host2.drain(slow, 92);
        }
    }
    while (!q.empty() || !slow.tx.empty()) {
        pumpOutbound(q, ev, tx, slow, nullptr);
        host2.drain(slow, 92);
    }
    const uint32_t dropped = q.dropped() - drops_before;
    CHECK(host2.decoder.errors() == 0);
    CHECK(host2.frames.size() + dropped == 500);
    uint32_t last = 0;
    bool first = true;
    for (const auto& f : host2.frames) {
        uint32_t idx;
        std::memcpy(&idx, f.data() + 2, 4);
        CHECK(first || idx > last);
        CHECK(f == frames[idx]);
        first = false;
        last = idx;
    }
    // At the real rates (215 frames/s) the same pipeline keeps up with no loss.
    q.clear();
    SimPort real;
    HostSide host3;
    const uint32_t drops_real = q.dropped();
    for (uint32_t ms = 0, i = 0; i < 500; ++ms) {
        if (ms * 215 / 1000 > i) { frames[i] = maxFrame(i, rng); CHECK(q.push(frames[i].data(), frames[i].size())); ++i; }
        pumpOutbound(q, ev, tx, real, nullptr);
        host3.drain(real, 92);
    }
    while (!q.empty() || !real.tx.empty()) { pumpOutbound(q, ev, tx, real, nullptr); host3.drain(real, 92); }
    CHECK(q.dropped() == drops_real && host3.frames.size() == 500 && host3.decoder.errors() == 0);

    // 3) Event barrier ordering: f0 f1 f2 E f3 f4.
    q.clear();
    SimPort p3;
    HostSide h3;
    for (uint32_t i = 0; i < 3; ++i) q.push(frames[i].data(), 20);
    n = buildMessageEvent(json, sizeof json, "log", "barrier");
    CHECK(ev.push(json, n, q.pushed()));
    for (uint32_t i = 3; i < 5; ++i) q.push(frames[i].data(), 20);
    pumpOutbound(q, ev, tx, p3, nullptr);
    h3.drain(p3, 100000);
    const std::vector<int> expected = {0, 0, 0, 1, 0, 0};
    CHECK(h3.order == expected);
    (void)g_frames;
    (void)g_events;
}

int main() {
    testAddresses();
    testJsonWriter();
    testEvents();
    testCommands();
    testRings();
    testTimersAndPolicies();
    testScanTable();
    testStatusView();
    testHostLoopback();
    testStalledHostAndBursts();
    std::printf("test_core2_bridge_native: all checks passed\n");
    return 0;
}
