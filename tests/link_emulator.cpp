// Native "virtual robot + Core2 bridge" for host-tool tests and demos.
//
// Serves the USB-serial packet protocol (docs/LINK_PROTOCOL.md) on a TCP port
// so host code can open it with pyserial: serial_for_url("socket://127.0.0.1:PORT").
// The robot side is the real firmware LinkSession (src/link_session.cpp) and
// RC arbiter (src/rc_source.h); motors, balance and flash are simulated.
//
//   clang++ -std=c++17 -O1 -Isrc -Ilib/hoplink/src tests/link_emulator.cpp src/link_session.cpp -o output/link_emulator
//   output/link_emulator --port 0 --token test-token      # prints "LISTENING <port>"
//
// Emulator-only bridge command for tests: {"cmd":"sim","radio_link":1,"radio_drive":0,"radio_arms":0}
// ("tilt":-170 places the idle robot on its back). By default the controls are
// the posture scheme (src/posture.h, the real state machine runs here): CH9
// master arm, CH10 stand/lay intent, CH3 macro buttons. --legacy-controls
// emulates robots before posture (CH9/CH10 group arming, CH7 select + CH11 tap).
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "balance_telemetry.h"
#include "hoplink.h"
#include "link_session.h"
#include "link_status.h"
#include "posture.h"
#include "rc_source.h"

using namespace hoplink;
using hoplink_robot::LinkSession;

namespace {

uint32_t nowMs() {
    using namespace std::chrono;
    static const auto start = steady_clock::now();
    return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now() - start).count());
}

struct Options {
    int port = 0;
    std::string token = "test-token";
    int drop_every = 0;          // drop every Nth bulk frame (LogData / LiveSample)
    bool start_connected = true;
    bool saved_log = false;      // create a saved run at startup
    bool legacy = false;         // robots before the posture control scheme
};

// Channel indices match firmware defaults (src/config.h, 0-based).
constexpr int CH_STEER = 0, CH_THROTTLE = 1, CH_SPEED = 4, CH_NUDGE = 3, CH_FAST = 5, CH_SELECT = 6,
              CH_ARMS = 8, CH_DRIVE = 9, CH_EXEC = 10, CH_MARK = 11;
bool high(uint16_t v) { return rc_source::normalize(v) > 0.5f; }

uint32_t fnv1a(const uint8_t* d, size_t n) {
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < n; ++i) { h ^= d[i]; h *= 16777619u; }
    return h;
}

class Robot : public hoplink_robot::LinkRobot {
public:
    explicit Robot(const Options& o) : _opt(o), _rng(1234) {
        if (o.saved_log) { startRun(nowMs(), "startup fixture"); for (int i = 0; i < 150; ++i) sample(nowMs() + 20u * i); endRun("fixture"); }
    }
    rc_source::VirtualRcMailbox mailbox;
    bool radio_link = false, radio_drive = false, radio_arms = false;
    bool reboot_requested = false;

    // ---- LinkRobot ------------------------------------------------------
    uint32_t nowMs() override { return ::nowMs(); }
    void randomBytes(uint8_t* out, size_t n) override { for (size_t i = 0; i < n; ++i) out[i] = static_cast<uint8_t>(_rng()); }
    const char* token() override { return _opt.token.c_str(); }
    void identity(HelloRsp& r) override {
        r.telemetry_schema = BALANCE_LOG_SCHEMA_VERSION;
        r.sample_size = sizeof(BalanceSample);
        r.capabilities = CAP_STATUS | CAP_LIVE_SAMPLES | CAP_RC_CONTROL | CAP_LOG_DOWNLOAD | CAP_OTA | CAP_BOOT_HEALTH
                       | (_opt.legacy ? 0 : CAP_POSTURE);
        copyText(r.firmware, sizeof(r.firmware), "hopscotch-emu");
        copyText(r.git_sha, sizeof(r.git_sha), "emulator");
        snprintf(r.build, sizeof(r.build), "%s %.5s", __DATE__, __TIME__);   // fits char[20]
        copyText(r.slot, sizeof(r.slot), _slot ? "app1" : "app0");
        r.uptime_ms = ::nowMs() - _boot_ms;
        const uint8_t map[CHANNEL_SLOTS] = {CH_STEER, CH_THROTTLE, CH_DRIVE, CH_ARMS, CH_EXEC, CH_MARK,
                                            CH_SELECT, CH_SPEED, CH_NUDGE, CH_FAST, CH_THROTTLE, CH_STEER};
        memcpy(r.channel_map, map, sizeof(map));
        r.rc_source = static_cast<uint8_t>(_arb.source());
    }
    bool status(Status& out) override {
        NetworkSnapshot s;
        s.sequence = ++_seq; s.uptime_ms = ::nowMs();
        s.drive_armed = _drive; s.arm_armed = _arms; s.arming = false;
        s.link_up = _active_up; s.radio_link_up = radio_link;
        s.rc_source = static_cast<uint8_t>(_arb.source());
        s.rearm_required = _rearm; s.balance_active = _state != 0;
        s.safe = !_drive && !_arms && _state == 0 && !_ota;
        s.maintenance = _ota;
        s.balance_state_id = _state;
        s.tilt = _tilt; s.rate = _rate; s.setpoint = _state == 2 ? 90.0f : 0.0f;
        if (!_opt.legacy)
            s.posture = static_cast<uint8_t>((static_cast<uint8_t>(_posture.state()) & 0x1F)
                                             | (static_cast<uint8_t>(_posture.macro()) << 5));
        s.voltage = 24.1f; s.current = (_drive || _arms) ? 1.2f : 0.1f; s.voltage_fresh = s.current_fresh = true;
        s.log_available = !_saved.empty();
        s.log_samples = static_cast<uint16_t>(_samples.size());
        s.boot_health = BOOT_VALID;
        static const char* names[] = {"IDLE", "TIPPING_UP", "BALANCING", "RETURN_ARMS", "LOWERING"};
        snprintf(s.balance_state, sizeof(s.balance_state), "%s", names[_state]);
        snprintf(s.end_reason, sizeof(s.end_reason), "%s", _end_reason.c_str());
        memcpy(s.channels, _channels, sizeof(s.channels));
        const uint8_t ids[6] = {10, 20, 30, 40, 1, 2};
        for (int i = 0; i < 6; ++i) {
            s.motors[i].id = ids[i]; s.motors[i].online = true;
            s.motors[i].enabled = i < 4 ? _drive : _arms;
            s.motors[i].pos = i < 4 ? _wheel_pos * (i % 2 ? -1.f : 1.f) : (i == 4 ? _arm_l : _arm_r);
            s.motors[i].temp = 31.5f; s.motors[i].age_ms = 4;
        }
        link_status::fromSnapshot(s, false, 210000, out);
        return true;
    }
    void disarm() override { _disarm_pending = true; }
    Code marker() override {
        if (_state == 0) return Code::NotAllowed;
        ++_marker; pushEvent(RunEventKind::Marker, "link marker"); return Code::Ok;
    }
    Code note(const char* text) override { _note = text; return Code::Ok; }
    void rcFrame(const uint16_t ch[16]) override { mailbox.write(ch, ::nowMs()); }
    void rcReject() override { mailbox.reject(); }
    void rcTake() override { mailbox.requestTake(); }
    void rcRelease() override { mailbox.requestRelease(); }
    void sessionChanged(bool c, bool a) override { mailbox.setSession(c, a); }
    bool rcState(uint32_t& version, RcStateMsg& out) override {
        const uint32_t v = mailbox.stateVersion();
        if (v == version) return false;
        version = v;
        out.source = static_cast<uint8_t>(mailbox.source());
        out.reason = static_cast<uint8_t>(mailbox.reason());
        uint16_t ch[16]; uint32_t rx = 0;
        out.frame_age_ms = mailbox.read(ch, rx) == rc_source::VirtualRcMailbox::Read::Ok
                         ? static_cast<uint16_t>(std::min<uint32_t>(rc_source::frameAge(::nowMs(), rx), 0xFFFF)) : 0xFFFF;
        out.frames_received = mailbox.frames();
        out.frames_rejected = mailbox.rejected();
        return true;
    }
    bool peekLiveSample(uint16_t& index, uint8_t sample[240]) override {
        if (_live.empty()) return false;
        index = _live.front().first;
        memcpy(sample, &_live.front().second, sizeof(BalanceSample));
        return true;
    }
    void popLiveSample() override { if (!_live.empty()) _live.pop_front(); }
    bool nextRunEvent(RunEventMsg& out) override {
        if (_events.empty()) return false;
        out = _events.front(); _events.pop_front(); return true;
    }
    Code snapshotLog(const uint8_t*& data, size_t& size) override {
        if (_drive || _arms || _state != 0 || _ota) return Code::NotAllowed;
        if (_saved.empty()) return Code::NoData;
        _snapshot = _saved;
        data = _snapshot.data(); size = _snapshot.size();
        return Code::Ok;
    }
    void releaseLog() override { _snapshot.clear(); }
    Code otaBegin(uint32_t size, char* reason, size_t n) override {
        if (_drive || _arms || _state != 0) { snprintf(reason, n, "disarm first"); return Code::NotAllowed; }
        if (size < 1024 || size > 3342336) { snprintf(reason, n, "invalid size"); return Code::BadArgument; }
        _ota = true; _image.clear(); _image.reserve(size);
        _disarm_pending = true;   // the firmware's OTA grant stops and disarms motors
        return Code::Ok;
    }
    bool otaWrite(const uint8_t* d, size_t n) override { _image.insert(_image.end(), d, d + n); return true; }
    Code otaEnd(char* reason, size_t n) override {
        if (_image.empty() || _image[0] != 0xE9) { snprintf(reason, n, "not an ESP image"); return Code::Failed; }
        snprintf(reason, n, "verified; rebooting");
        reboot_requested = true;
        return Code::Ok;
    }
    void otaAbort(const char*) override { _ota = false; _image.clear(); }

    void rebooted() {
        _slot ^= 1; _ota = false; _boot_ms = ::nowMs(); _drive = _arms = false; _rearm = true;
        _state = 0; _live.clear(); _events.clear(); reboot_requested = false;
        _arb = rc_source::Arbiter(); mailbox.publishState(RcSource::Radio, RcReason::None);
        _posture = posture::Controller(); _buttons = macros::Buttons(); _tilt = 0; _arm_l = _arm_r = 0;
    }
    void setTilt(float tilt) { if (_state == 0) _tilt = tilt; }

    // ---- simulated control task (called every 20 ms) --------------------
    void tick() {
        const uint32_t now = ::nowMs();
        uint16_t fresh[16]; uint32_t rx = 0;
        switch (mailbox.read(fresh, rx)) {
        case rc_source::VirtualRcMailbox::Read::Ok: memcpy(_link_ch, fresh, sizeof(_link_ch)); _link_rx = rx; _link_have = true; break;
        case rc_source::VirtualRcMailbox::Read::NoFrame: _link_have = false; break;
        case rc_source::VirtualRcMailbox::Read::Busy: break;
        }
        const bool have = _link_have;
        const uint16_t* link_ch = _link_ch;
        const uint32_t age = have ? rc_source::frameAge(now, _link_rx) : UINT32_MAX;
        rc_source::Inputs in;
        in.now_ms = now;
        in.radio_link_up = radio_link; in.radio_drive_sw = radio_drive; in.radio_arms_sw = radio_arms;
        in.all_disarmed = !_drive && !_arms;
        in.idle = _state == 0 && !_ota;
        in.link_connected = mailbox.connected(); in.link_authenticated = mailbox.authenticated();
        in.link_session = mailbox.sessionEpoch();
        in.link_frame_valid = have; in.link_frame_age_ms = age;
        in.link_drive_sw = have && high(link_ch[CH_DRIVE]); in.link_arms_sw = have && high(link_ch[CH_ARMS]);
        in.take_request = mailbox.takeRequested(); in.release_request = mailbox.releaseRequested();
        in.disarm_request = _disarm_pending;
        const auto out = _arb.update(in);
        if (out.report) mailbox.publishState(out.source, out.reason);
        if (_disarm_pending || out.force_disarm) { _disarm_pending = false; disarmAll("link disarm"); }
        const bool link = _arb.source() == RcSource::Link;
        if (link) { if (have) memcpy(_channels, link_ch, sizeof(_channels)); }  // NOLINT
        else {
            for (auto& c : _channels) c = CRSF_MID;
            _channels[CH_DRIVE] = radio_drive ? CRSF_MAX : CRSF_MIN;
            _channels[CH_ARMS] = radio_arms ? CRSF_MAX : CRSF_MIN;
        }
        _active_up = link ? age <= RC_FRAME_TIMEOUT_MS : radio_link;
        const float previous_tilt = _tilt;
        if (!_opt.legacy) {
            tickPosture(now, out.reset_edges, link);
            float d = _tilt - previous_tilt;
            if (d > 180) d -= 360;
            if (d < -180) d += 360;
            _rate = d / 0.02f;
            return;
        }
        const bool drive_sw = high(_channels[CH_DRIVE]), arms_sw = high(_channels[CH_ARMS]);
        const bool exec = high(_channels[CH_EXEC]), mark = high(_channels[CH_MARK]), select = high(_channels[CH_SELECT]);
        if (out.reset_edges) { _prev_drive = drive_sw; _prev_arms = arms_sw; _prev_exec = exec; _prev_mark = mark; }
        if (_active_up && !_ota) {
            if (!drive_sw && !arms_sw) _rearm = false;
            if (drive_sw && !_rearm) _drive = true;
            if (arms_sw && !_rearm) _arms = true;
            if (!drive_sw && _prev_drive) { if (_state) endRun("drive disarmed"); _drive = false; }
            if (!arms_sw && _prev_arms) { if (_state) endRun("arms disarmed"); _arms = false; }
            if (exec && !_prev_exec) {
                if (select && _state == 0 && _drive && _arms) startRun(now, _note.c_str());
                else if (_state == 2) { _state = 4; _phase_ms = now; }
            }
            if (mark && !_prev_mark && _state) marker();
        } else if (_state) {
            endRun(link ? "BLE RC loss" : "CRSF link loss");
        }
        _prev_drive = drive_sw; _prev_arms = arms_sw; _prev_exec = exec; _prev_mark = mark;
        if (_state == 1 && now - _phase_ms > 1000) { _state = 2; _phase_ms = now; }
        if (_state == 4 && now - _phase_ms > 1000) endRun("lowered");
        if (_state) sample(now);
        _wheel_pos += _drive ? rc_source::normalize(_channels[CH_THROTTLE]) * 0.2f : 0.0f;
    }

private:
    static float deadband(float v) { return std::fabs(v) < 0.061f ? 0.0f : v; }
    static float toward(float v, float goal, float step) {
        return std::fabs(goal - v) <= step ? goal : v + (goal > v ? step : -step);
    }
    // The real posture state machine with simulated motors, balance and poses.
    void tickPosture(uint32_t now, bool reset_edges, bool link) {
        const bool master = high(_channels[CH_ARMS]), stand = high(_channels[CH_DRIVE]);
        const bool mark = high(_channels[CH_MARK]);
        if (reset_edges) { _prev_master = master; _prev_mark = mark; _buttons.reset(); }
        posture::Input in;
        in.now_ms = now; in.dt = 0.02f;
        in.rc_ok = _active_up && !_ota;
        in.master = master; in.stand = stand; in.reset_edges = reset_edges;
        in.rearm_required = _rearm;
        in.drive_armed = _drive; in.arms_armed = _arms;
        in.motors_ok = in.imu_ok = in.volts_fresh = true; in.volts = 24.1f;
        in.balance = _state; in.tilt = _tilt; in.rate = _rate; in.yaw_rate = _yaw_rate;
        in.arm_left = _arm_l; in.arm_right = _arm_r; in.torque_left = in.torque_right = 0.3f;
        in.fwd_valid = true;
        in.throttle = deadband(rc_source::normalize(_channels[CH_THROTTLE]));
        in.steering = deadband(rc_source::normalize(_channels[CH_STEER]));
        in.nudge = deadband(rc_source::normalize(_channels[CH_NUDGE]));
        in.macro_press = _buttons.update(now, _channels[macros::CHANNEL], _active_up);
        in.macro_channel = _buttons.present(now);
        const posture::State before = _posture.state();
        const posture::Output po = _posture.update(in);
        if (_active_up && !_ota) {
            if (!master && !stand) _rearm = false;
            if (master && !_rearm) { _arms = true; if (!po.drive_release) _drive = true; }
            if (!master && _prev_master) { if (_state) endRun("master disarm (SA)"); _drive = _arms = false; _rearm = true; }
            if (po.drive_release) _drive = false;
            if (mark && !_prev_mark && _state) marker();
        } else if (_state) {
            endRun(link ? "BLE RC loss" : "CRSF link loss");
        }
        _prev_master = master; _prev_mark = mark;
        if (_state && !po.balance_enable) endRun("balance switch off");
        if (po.balance_request) {
            if (_state == 0 && _drive && _arms && std::fabs(_tilt) <= 12.0f) startRun(now, _note.c_str());
            else if (_state == 2) { _state = 4; _phase_ms = now; }
        }
        if (_state == 1 && now - _phase_ms > 1000) { _state = 2; _phase_ms = now; }
        if (_state == 4 && now - _phase_ms > 1000) endRun("lowered");
        if (_state) sample(now);
        // Arms follow posture targets while balance is idle.
        if (!_state && po.arms_own) {
            const float step = std::fmin(po.arm_speed, 6.0f) * 0.02f;
            _arm_l = toward(_arm_l, po.arm_left, step);
            _arm_r = toward(_arm_r, po.arm_right, step);
        }
        // Lever kinematics: the body follows the arm lever, then drops.
        const posture::State st = _posture.state();
        if (st != before && (st == posture::State::SelfRighting || st == posture::State::Flipping)) {
            _lever_base = _arm_l; _landed = false;
        }
        if (!_state && !_landed && st == posture::State::SelfRighting && _posture.flags() & posture::F_ARMS_OWNED) {
            const float n = _arm_l - _lever_base;
            // Compressed in time (the robot needs ~2.4 rad): lands at 1.2 rad.
            if (n >= 1.2f) { _landed = true; _tilt = 2.0f; }
            else { const float u = 190.0f - std::fmin(100.0f, n / 1.1f * 82.0f); _tilt = u > 180 ? u - 360 : u; }
        } else if (!_state && !_landed && st == posture::State::Flipping) {
            const float n = _lever_base - _arm_l;
            if (n >= 1.0f) { _landed = true; _tilt = -172.0f; }   // the robot: ~2.0 rad
            else _tilt = std::fmin(78.0f, n / 0.9f * 78.0f);
        }
        _yaw_rate = po.ground_inject ? po.ground_steering * 200.0f : (po.pilot_inject ? po.pilot_turn * 150.0f : 0.0f);
        const float thr = po.ground_inject ? po.ground_throttle : rc_source::normalize(_channels[CH_THROTTLE]);
        _wheel_pos += _drive && !po.ground_hold ? thr * 0.2f : 0.0f;
    }

    void pushEvent(RunEventKind kind, const char* text) {
        RunEventMsg e{};
        e.kind = static_cast<uint8_t>(kind); e.marker = _marker; e.run_id = _run_id; e.uptime_ms = ::nowMs();
        copyText(e.text, sizeof(e.text), text);
        if (_events.size() < 32) _events.push_back(e);
    }
    void startRun(uint32_t now, const char* note) {
        _state = 1; _phase_ms = now; _run_start = now; _samples.clear(); _marker = 0; ++_run_id;
        _run_note = note ? note : "";
        _end_reason.clear();
        pushEvent(RunEventKind::Started, _run_note.c_str());
    }
    void sample(uint32_t now) {
        if (_samples.size() >= BALANCE_LOG_MAX_SAMPLES) return;
        BalanceSample s{};
        s.t_ms = now - _run_start; s.sample_dt_ms = 20; s.state = _state; s.marker = _marker;
        s.inner_ticks = 4;
        const float t = s.t_ms / 1000.0f;
        _tilt = _state == 1 ? std::min(90.0f, t * 90.0f) : 90.0f + 1.5f * std::sin(t * 3.0f);
        s.roll = _tilt; s.roll_rate = 4.5f * std::cos(t * 3.0f); s.setpoint = _state == 2 ? 90.0f : 0.0f;
        s.angle_err = s.roll - s.setpoint; s.bus_voltage = 24.1f; s.total_current = 2.0f;
        s.arm_l = 3.9f; s.arm_r = 3.5f; s.pilot_flags = 8;
        const uint16_t index = static_cast<uint16_t>(_samples.size());
        _samples.push_back(s);
        if (_live.size() < 64) _live.emplace_back(index, s);
    }
    void endRun(const char* reason) {
        if (!_state && _samples.empty()) return;
        if (!_opt.legacy && _state) _tilt = 0.5f;   // lowered, or fell flat
        _state = 0; _end_reason = reason;
        BalanceLogFileHeader h{};
        h.magic = BALANCE_LOG_MAGIC; h.schema_version = BALANCE_LOG_SCHEMA_VERSION;
        h.header_size = sizeof(h); h.sample_size = sizeof(BalanceSample); h.reserved = 1 | 2 | 4 | 64 | 256 | 512 | 1024;
        h.sample_count = static_cast<uint32_t>(_samples.size());
        h.start_uptime_ms = _run_start; h.end_uptime_ms = ::nowMs();
        h.checksum = fnv1a(reinterpret_cast<const uint8_t*>(_samples.data()), _samples.size() * sizeof(BalanceSample));
        copyText(h.build_date, sizeof(h.build_date), "Nov 28 2026");
        copyText(h.build_time, sizeof(h.build_time), "12:00:00");
        copyText(h.test_note, sizeof(h.test_note), _run_note.c_str());
        copyText(h.end_reason, sizeof(h.end_reason), reason);
        h.config.inner_kp = 2.0f; h.config.inner_kd = 0.08f; h.config.balance_loop_hz = 200; h.config.control_loop_hz = 50;
        h.config.log_duration_ms = 120000;
        _saved.assign(reinterpret_cast<const uint8_t*>(&h), reinterpret_cast<const uint8_t*>(&h) + sizeof(h));
        const auto* p = reinterpret_cast<const uint8_t*>(_samples.data());
        _saved.insert(_saved.end(), p, p + _samples.size() * sizeof(BalanceSample));
        pushEvent(RunEventKind::Ended, reason);
        pushEvent(RunEventKind::LogSaved, "saved");
    }
    void disarmAll(const char* why) {
        if (_state) endRun(why);
        _drive = _arms = false; _rearm = true;
    }

    Options _opt;
    std::mt19937 _rng;
    rc_source::Arbiter _arb;
    uint16_t _channels[16] = {}, _link_ch[16] = {};
    uint32_t _link_rx = 0;
    bool _link_have = false;
    bool _drive = false, _arms = false, _rearm = true, _active_up = false, _ota = false, _disarm_pending = false;
    bool _prev_drive = false, _prev_arms = false, _prev_exec = false, _prev_mark = false, _prev_master = false;
    posture::Controller _posture;
    macros::Buttons _buttons;
    float _rate = 0, _yaw_rate = 0, _arm_l = 0, _arm_r = 0, _lever_base = 0;
    bool _landed = false;
    uint8_t _state = 0;
    uint16_t _marker = 0;
    uint32_t _seq = 0, _phase_ms = 0, _run_start = 0, _run_id = 0, _boot_ms = 0;
    int _slot = 0;
    float _tilt = 0, _wheel_pos = 0;
    std::string _note, _run_note, _end_reason;
    std::vector<BalanceSample> _samples;
    std::deque<std::pair<uint16_t, BalanceSample>> _live;
    std::deque<RunEventMsg> _events;
    std::vector<uint8_t> _saved, _snapshot, _image;
};

class SocketTransport : public hoplink_robot::LinkTransport {
public:
    explicit SocketTransport(const Options& o) : _opt(o) {}
    int fd = -1;
    std::string out;
    bool disconnect_requested = false;
    bool send(const uint8_t* frame, size_t len) override {
        if (fd < 0) return true;
        if (out.size() > 32 * 1024) return false;   // emulate BLE buffer backpressure
        const Type t = static_cast<Type>(frame[0]);
        if (_opt.drop_every > 0 && (t == Type::LogData || t == Type::LiveSample) && ++_bulk % _opt.drop_every == 0)
            return true;                                // "lost" after acceptance
        packet(CHAN_LINK, frame, len);
        return true;
    }
    uint16_t mtu() const override { return PREFERRED_MTU; }
    void disconnect() override { disconnect_requested = true; }
    void packet(uint8_t chan, const uint8_t* body, size_t len) {
        uint8_t wire[MAX_PACKET_WIRE];
        const size_t n = encodePacket(chan, body, len, wire, sizeof(wire));
        out.append(reinterpret_cast<const char*>(wire), n);
    }
    void json(const std::string& s) { packet(CHAN_BRIDGE, reinterpret_cast<const uint8_t*>(s.data()), s.size()); }
    void flush() {
        while (fd >= 0 && !out.empty()) {
            const ssize_t n = ::send(fd, out.data(), out.size(), 0);
            if (n <= 0) return;
            out.erase(0, static_cast<size_t>(n));
        }
    }
private:
    Options _opt;
    uint32_t _bulk = 0;
};

bool jsonHas(const std::string& s, const char* key, const char* value) {
    const std::string k = std::string("\"") + key + "\"";
    auto p = s.find(k);
    if (p == std::string::npos) return false;
    p = s.find(':', p);
    if (p == std::string::npos) return false;
    const std::string v = std::string("\"") + value + "\"";
    return s.compare(s.find_first_not_of(" ", p + 1), v.size(), v) == 0;
}
int jsonInt(const std::string& s, const char* key, int fallback) {
    const std::string k = std::string("\"") + key + "\"";
    auto p = s.find(k);
    if (p == std::string::npos) return fallback;
    p = s.find(':', p);
    if (p == std::string::npos) return fallback;
    const std::string rest = s.substr(p + 1);
    if (rest.find("true") == rest.find_first_not_of(" ")) return 1;
    if (rest.find("false") == rest.find_first_not_of(" ")) return 0;
    return std::atoi(rest.c_str());
}

volatile std::sig_atomic_t stop = 0;

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--port" && i + 1 < argc) opt.port = std::atoi(argv[++i]);
        else if (a == "--token" && i + 1 < argc) opt.token = argv[++i];
        else if (a == "--drop-every" && i + 1 < argc) opt.drop_every = std::atoi(argv[++i]);
        else if (a == "--start-disconnected") opt.start_connected = false;
        else if (a == "--saved-log") opt.saved_log = true;
        else if (a == "--legacy-controls") opt.legacy = true;
        else { fprintf(stderr, "usage: %s [--port N] [--token T] [--drop-every N] [--start-disconnected] [--saved-log] [--legacy-controls]\n", argv[0]); return 2; }
    }
    std::signal(SIGINT, [](int) { stop = 1; });
    std::signal(SIGTERM, [](int) { stop = 1; });
    std::signal(SIGPIPE, SIG_IGN);

    const int listener = socket(AF_INET, SOCK_STREAM, 0);
    int yes = 1;
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(static_cast<uint16_t>(opt.port));
    if (bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) || listen(listener, 1)) { perror("bind/listen"); return 1; }
    fcntl(listener, F_SETFL, fcntl(listener, F_GETFL) | O_NONBLOCK);   // a stale readiness never blocks accept()
    socklen_t alen = sizeof(addr);
    getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &alen);
    printf("LISTENING %d\n", ntohs(addr.sin_port));
    fflush(stdout);

    Robot robot(opt);
    SocketTransport tx(opt);
    LinkSession session(robot, tx);
    PacketDecoder decoder;
    bool ble_connected = false;
    uint32_t last_tick = nowMs(), reboot_at = 0, reconnect_at = 0;

    auto bleConnect = [&]() {
        if (ble_connected) return;
        ble_connected = true;
        session.onConnect();
        tx.json("{\"evt\":\"connected\",\"addr\":\"emu:00:00:00:00:01\",\"name\":\"Hopscotch\",\"rssi\":-42,\"mtu\":247}");
    };
    auto bleDisconnect = [&](const char* reason) {
        if (!ble_connected) return;
        ble_connected = false;
        session.onDisconnect();
        tx.json(std::string("{\"evt\":\"disconnected\",\"reason\":\"") + reason + "\"}");
    };

    while (!stop) {
        fd_set rd;
        FD_ZERO(&rd);
        FD_SET(listener, &rd);
        int maxfd = listener;
        if (tx.fd >= 0) { FD_SET(tx.fd, &rd); if (tx.fd > maxfd) maxfd = tx.fd; }
        timeval tv{0, 1000};
        if (select(maxfd + 1, &rd, nullptr, nullptr, &tv) < 0) continue;   // EINTR: re-check stop
        if (FD_ISSET(listener, &rd)) {
            const int c = accept(listener, nullptr, nullptr);
            if (c >= 0) {
                if (tx.fd >= 0) close(tx.fd);
                tx.fd = c; tx.out.clear();
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
                fcntl(c, F_SETFL, fcntl(c, F_GETFL) | O_NONBLOCK);
                if (opt.start_connected) bleConnect();
            }
        }
        if (tx.fd >= 0 && FD_ISSET(tx.fd, &rd)) {
            uint8_t buf[4096];
            const ssize_t n = recv(tx.fd, buf, sizeof(buf), 0);
            if (n <= 0) { close(tx.fd); tx.fd = -1; bleDisconnect("host closed"); continue; }
            for (ssize_t i = 0; i < n; ++i) {
                if (!decoder.feed(buf[i])) continue;
                if (decoder.chan() == CHAN_LINK) {
                    if (ble_connected) session.onFrame(decoder.body(), decoder.length());
                    else tx.json("{\"evt\":\"error\",\"msg\":\"not connected\"}");
                    continue;
                }
                const std::string cmd(reinterpret_cast<const char*>(decoder.body()), decoder.length());
                if (jsonHas(cmd, "cmd", "hello")) tx.json("{\"evt\":\"hello\",\"fw\":\"hoplink-emulator\",\"version\":\"1.0.0\",\"proto\":1}");
                else if (jsonHas(cmd, "cmd", "status")) {
                    const auto& st = session.stats();
                    char s[240];
                    snprintf(s, sizeof(s), "{\"evt\":\"status\",\"state\":\"%s\",\"peer\":\"emu:00:00:00:00:01\",\"name\":\"Hopscotch\",\"rssi\":-42,\"mtu\":247,\"interval_ms\":15,\"tx_frames\":%u,\"rx_frames\":%u,\"uptime_ms\":%u}",
                             ble_connected ? "connected" : "idle", st.tx_frames, st.rx_frames, nowMs());
                    tx.json(s);
                }
                else if (jsonHas(cmd, "cmd", "scan")) tx.json("{\"evt\":\"scan\",\"devices\":[{\"addr\":\"emu:00:00:00:00:01\",\"name\":\"Hopscotch\",\"rssi\":-42}]}");
                else if (jsonHas(cmd, "cmd", "connect")) bleConnect();
                else if (jsonHas(cmd, "cmd", "disconnect")) bleDisconnect("host request");
                else if (jsonHas(cmd, "cmd", "auto")) tx.json("{\"evt\":\"log\",\"msg\":\"auto reconnect setting accepted\"}");
                else if (jsonHas(cmd, "cmd", "sim")) {
                    robot.radio_link = jsonInt(cmd, "radio_link", robot.radio_link) != 0;
                    robot.radio_drive = jsonInt(cmd, "radio_drive", robot.radio_drive) != 0;
                    robot.radio_arms = jsonInt(cmd, "radio_arms", robot.radio_arms) != 0;
                    if (cmd.find("\"tilt\"") != std::string::npos) robot.setTilt(static_cast<float>(jsonInt(cmd, "tilt", 0)));
                    tx.json("{\"evt\":\"log\",\"msg\":\"sim updated\"}");
                } else tx.json("{\"evt\":\"error\",\"msg\":\"unknown command\"}");
            }
        }
        const uint32_t now = nowMs();
        if (now - last_tick >= 20) { last_tick = now; robot.tick(); }
        if (ble_connected) session.poll();
        if (tx.disconnect_requested) { tx.disconnect_requested = false; bleDisconnect("robot closed"); reconnect_at = now + 500; }
        if (robot.reboot_requested && !reboot_at) reboot_at = now + 1000;
        if (reboot_at && now >= reboot_at) {
            reboot_at = 0;
            bleDisconnect("robot reboot");
            robot.rebooted();
            reconnect_at = now + 1500;
        }
        if (reconnect_at && now >= reconnect_at && tx.fd >= 0) { reconnect_at = 0; bleConnect(); }
        tx.flush();
    }
    return 0;
}
