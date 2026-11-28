#pragma once
// Read-only decoding of robot Status frames the bridge forwards, and the text
// shown on the Core2 screen. Pure C++ so the formatter is unit-tested; the
// UI module only paints these lines.
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "ble_addr.h"
#include "bridge_config.h"
#include "bridge_logic.h"
#include "hoplink.h"

namespace bridge {

// Motor order in hoplink::Status::motors follows the robot's MotorRole:
// 0 front-right, 1 back-right, 2 back-left, 3 front-left, 4 arm-left, 5 arm-right.
constexpr size_t WHEEL_COUNT = 4;

struct RobotView {
    bool valid = false;
    uint32_t received_ms = 0;     // bridge millis() when decoded
    uint32_t robot_uptime_ms = 0;
    uint16_t flags = 0;
    uint8_t rc_source = 0;
    uint8_t balance_state = 0;
    int8_t rc_rssi = 0;
    uint8_t lq = 0;
    uint16_t rc_age_ms = 0;
    float tilt = 0, voltage = 0;
    float wheel_vel[WHEEL_COUNT] = {};
    char state_name[13] = {};
    char end_reason[25] = {};
};

// Decodes a forwarded link frame if it is a Status. Tolerates shorter (older)
// payloads as long as they reach the motor array, and longer (newer) ones.
inline bool decodeStatusFrame(const uint8_t* frame, size_t len, uint32_t now_ms, RobotView& out) {
    if (len < hoplink::FRAME_HEADER || frame[0] != static_cast<uint8_t>(hoplink::Type::Status)) return false;
    hoplink::Status st;
    constexpr size_t kMin = offsetof(hoplink::Status, channels);
    if (!hoplink::readPayload(frame + hoplink::FRAME_HEADER, len - hoplink::FRAME_HEADER, st, kMin)) return false;
    RobotView v;
    v.valid = true;
    v.received_ms = now_ms;
    v.robot_uptime_ms = st.uptime_ms;
    v.flags = st.flags;
    v.rc_source = st.rc_source;
    v.balance_state = st.balance_state;
    v.rc_rssi = st.rssi;
    v.lq = st.lq;
    v.rc_age_ms = st.rc_age_ms;
    v.tilt = st.tilt;
    v.voltage = st.voltage;
    for (size_t i = 0; i < WHEEL_COUNT; ++i) v.wheel_vel[i] = st.motors[i].vel;
    sanitizeName(v.state_name, sizeof v.state_name, st.state_name, sizeof st.state_name);
    sanitizeName(v.end_reason, sizeof v.end_reason, st.end_reason, sizeof st.end_reason);
    out = v;
    return true;
}

// Robot BalanceState ids (src/balance_controller.h), used when the robot did
// not fill state_name.
inline const char* balanceStateName(uint8_t s) {
    switch (s) {
        case 0: return "idle";
        case 1: return "tipping up";
        case 2: return "balancing";
        case 3: return "returning arms";
        case 4: return "lowering";
        default: return "state ?";
    }
}

// ---------------------------------------------------------------------------
// Screen text
// ---------------------------------------------------------------------------
constexpr size_t UI_COLS = 40;      // 320 px / 8 px font
constexpr size_t UI_LINES = 11;     // 11 x 16 px rows above the STOP area

enum class Tone : uint8_t { Normal, Title, Good, Warn, Bad, Dim };

struct UiLine {
    char text[UI_COLS + 1] = {};
    Tone tone = Tone::Normal;
};

struct UiModel {
    uint32_t now_ms = 0;
    LinkInfo link;
    CounterSnapshot counters;
    uint32_t to_robot_rate = 0, from_robot_rate = 0;
    bool host_active = false;
    bool polling = false;
    RobotView robot;
};

inline void setLine(UiLine& line, Tone tone, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
inline void setLine(UiLine& line, Tone tone, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    vsnprintf(line.text, sizeof line.text, fmt, args);
    va_end(args);
    line.tone = tone;
}

inline void formatDuration(char* out, size_t cap, uint32_t ms) {
    const uint32_t s = ms / 1000u;
    if (s < 60) snprintf(out, cap, "%us", static_cast<unsigned>(s));
    else if (s < 3600) snprintf(out, cap, "%um%02us", static_cast<unsigned>(s / 60), static_cast<unsigned>(s % 60));
    else snprintf(out, cap, "%uh%02um", static_cast<unsigned>(s / 3600), static_cast<unsigned>(s / 60 % 60));
}

// Signed value with one decimal, e.g. "+1.2" / "-0.4" (avoids "%+.1f" "-0.0").
inline void formatSigned1(char* out, size_t cap, float v) {
    long tenths = static_cast<long>(v * 10.0f + (v >= 0 ? 0.5f : -0.5f));
    const char sign = tenths < 0 ? '-' : '+';
    if (tenths < 0) tenths = -tenths;
    if (tenths > 99999) tenths = 99999;
    snprintf(out, cap, "%c%ld.%ld", sign, tenths / 10, tenths % 10);
}

inline const char* stateLabel(LinkState s) {
    switch (s) {
        case LinkState::Scanning: return "SCANNING";
        case LinkState::Connecting: return "CONNECTING";
        case LinkState::Connected: return "CONNECTED";
        default: return "IDLE";
    }
}

inline Tone stateTone(LinkState s) {
    switch (s) {
        case LinkState::Connected: return Tone::Good;
        case LinkState::Idle: return Tone::Bad;
        default: return Tone::Warn;
    }
}

inline void formatHeader(const UiModel& m, UiLine& line, const char* page) {
    setLine(line, Tone::Title, "HOPSCOTCH BRIDGE %-6s %-5s host:%s", FW_VERSION, page, m.host_active ? "ON" : "--");
}

inline void formatLinkLines(const UiModel& m, UiLine& state, UiLine& addr, UiLine& radio) {
    const LinkInfo& l = m.link;
    char peer[ADDR_TEXT];
    formatAddr(l.peer.valid ? l.peer : l.last, peer);
    if (l.state == LinkState::Idle) {
        char retry[28] = "";
        if (l.auto_on && l.retry_in_ms) snprintf(retry, sizeof retry, "retry %u.%us", static_cast<unsigned>(l.retry_in_ms / 1000), static_cast<unsigned>(l.retry_in_ms % 1000 / 100));
        setLine(state, Tone::Bad, "BLE %-10s %s", "IDLE", l.auto_on ? (retry[0] ? retry : "auto on") : "auto OFF");
    } else {
        setLine(state, stateTone(l.state), "BLE %-10s %s", stateLabel(l.state), l.name[0] ? l.name : "");
    }
    if (l.state == LinkState::Connected) {
        char rssi[8] = "?";
        if (l.rssi_valid) snprintf(rssi, sizeof rssi, "%d", l.rssi);
        setLine(addr, Tone::Normal, "    %s  rssi %s", peer, rssi);
        const unsigned itvl = static_cast<unsigned>(intervalHundredthsMs(l.itvl));
        setLine(radio, l.mtu >= hoplink::PREFERRED_MTU ? Tone::Normal : Tone::Warn, "    mtu %u  interval %u.%02u ms", static_cast<unsigned>(l.mtu), itvl / 100, itvl % 100);
    } else {
        setLine(addr, Tone::Dim, "    %s%s", peer[0] ? (l.peer.valid ? "target " : "last ") : "no robot remembered", peer);
        setLine(radio, Tone::Dim, "    connects %u  drops %u", static_cast<unsigned>(l.connects), static_cast<unsigned>(l.disconnects));
    }
}

inline void formatRobotLines(const UiModel& m, UiLine* out /* 4 lines */) {
    const RobotView& r = m.robot;
    const bool connected = m.link.state == LinkState::Connected;
    if (!connected || !r.valid) {
        setLine(out[0], Tone::Dim, "robot status: %s", connected ? "waiting..." : "not connected");
        setLine(out[1], Tone::Dim, "%s", "");
        setLine(out[2], Tone::Dim, "%s", "");
        setLine(out[3], Tone::Dim, "%s", "");
        return;
    }
    const uint32_t age = elapsed(m.now_ms, r.received_ms);
    const bool stale = age >= 2000;
    const bool drive = r.flags & hoplink::ST_DRIVE_ARMED, arms = r.flags & hoplink::ST_ARM_ARMED;
    const char* src = r.rc_source == static_cast<uint8_t>(hoplink::RcSource::Link) ? "LINK" : "radio";
    setLine(out[0], stale ? Tone::Dim : ((drive || arms) ? Tone::Bad : Tone::Good), "DRIVE %-5s ARMS %-5s ctl %s%s",
            drive ? "ARMED" : "safe", arms ? "ARMED" : "safe", src, (r.flags & hoplink::ST_REARM_REQUIRED) ? " rearm" : "");
    char tilt[12];
    formatSigned1(tilt, sizeof tilt, r.tilt);
    const char* bal = r.state_name[0] ? r.state_name : balanceStateName(r.balance_state);
    if (stale) {
        char a[12];
        formatDuration(a, sizeof a, age);
        setLine(out[1], Tone::Dim, "bal %-12s tilt %s  STALE %s", bal, tilt, a);
    } else {
        setLine(out[1], (r.flags & hoplink::ST_BALANCE_ACTIVE) ? Tone::Warn : Tone::Normal, "bal %-12s tilt %s deg", bal, tilt);
    }
    char volts[12];
    formatSigned1(volts, sizeof volts, r.voltage);
    const bool radio_up = r.flags & hoplink::ST_RADIO_LINK_UP, link_up = r.flags & hoplink::ST_RC_LINK_UP;
    setLine(out[2], radio_up ? Tone::Normal : Tone::Warn, "batt %sV  radio %s lq %u  rc %s",
            volts + (volts[0] == '+' ? 1 : 0), radio_up ? "up" : "DOWN", static_cast<unsigned>(r.lq), link_up ? "fresh" : "stale");
    char w[WHEEL_COUNT][12];
    for (size_t i = 0; i < WHEEL_COUNT; ++i) formatSigned1(w[i], sizeof w[i], r.wheel_vel[i]);
    // Display front-left, front-right, back-left, back-right.
    setLine(out[3], Tone::Normal, "wheel FL%s FR%s BL%s BR%s", w[3], w[0], w[2], w[1]);
}

inline void formatMainPage(const UiModel& m, UiLine (&lines)[UI_LINES]) {
    formatHeader(m, lines[0], "");
    formatLinkLines(m, lines[1], lines[2], lines[3]);
    const CounterSnapshot& c = m.counters;
    const bool drops = c.to_robot_drop || c.from_robot_drop || c.decode_errors;
    setLine(lines[4], Tone::Normal, "to robot %5u/s   from robot %5u/s", static_cast<unsigned>(m.to_robot_rate), static_cast<unsigned>(m.from_robot_rate));
    setLine(lines[5], drops ? Tone::Warn : Tone::Dim, "drop tx %u rx %u  serial err %u%s", static_cast<unsigned>(c.to_robot_drop),
            static_cast<unsigned>(c.from_robot_drop), static_cast<unsigned>(c.decode_errors), m.polling ? "  poll" : "");
    formatRobotLines(m, &lines[6]);
    setLine(lines[10], Tone::Dim, "%s", "A/STOP=disarm  B=reconnect  C=details");
}

inline void formatDetailsPage(const UiModel& m, UiLine (&lines)[UI_LINES]) {
    formatHeader(m, lines[0], "info");
    const CounterSnapshot& c = m.counters;
    char up[12];
    formatDuration(up, sizeof up, m.now_ms);
    setLine(lines[1], Tone::Normal, "build %.16s  up %s", FW_BUILD, up);
    setLine(lines[2], Tone::Normal, "to robot   %10u  drop %u", static_cast<unsigned>(c.to_robot), static_cast<unsigned>(c.to_robot_drop));
    setLine(lines[3], Tone::Normal, "from robot %10u  drop %u", static_cast<unsigned>(c.from_robot), static_cast<unsigned>(c.from_robot_drop));
    setLine(lines[4], Tone::Normal, "host pkts  %10u  err %u", static_cast<unsigned>(c.host_packets), static_cast<unsigned>(c.decode_errors));
    setLine(lines[5], Tone::Normal, "own frames %10u  ev drop %u", static_cast<unsigned>(c.own_frames), static_cast<unsigned>(c.events_dropped));
    const LinkInfo& l = m.link;
    setLine(lines[6], Tone::Normal, "connects %u  disconnects %u", static_cast<unsigned>(l.connects), static_cast<unsigned>(l.disconnects));
    if (l.disconnects) setLine(lines[7], Tone::Normal, "last drop %d: %s", reportedReason(l.last_reason), disconnectReasonText(l.last_reason));
    else setLine(lines[7], Tone::Dim, "%s", "last drop: none");
    char last[ADDR_TEXT];
    formatAddr(l.last, last);
    setLine(lines[8], Tone::Normal, "auto %s  last %s", l.auto_on ? "on " : "OFF", last[0] ? last : "none");
    const RobotView& r = m.robot;
    if (r.valid && l.state == LinkState::Connected) {
        char ru[12];
        formatDuration(ru, sizeof ru, r.robot_uptime_ms);
        setLine(lines[9], Tone::Normal, "robot up %s  end %s", ru, r.end_reason[0] ? r.end_reason : "-");
    } else {
        setLine(lines[9], Tone::Dim, "%s", "robot: no status");
    }
    setLine(lines[10], Tone::Dim, "%s", "A/STOP=disarm  B=reconnect  C=main");
}

}  // namespace bridge
