#pragma once
// GX12 macro buttons (SW1-SW6 encoded on CH3) and bounded, interruptible
// macro sequences. Header-only and Arduino-free: tests/test_macros.cpp runs it
// natively. Design and safety rules: docs/RADIO_CONTROLS.md.
//
// The robot owns every sequence. The radio only announces "button k pressed";
// a lost, repeated or ambiguous channel value never starts a macro twice.
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace macros {

// ---------------------------------------------------------------------------
// CH3 encoding. EdgeTX mixer on CH3, one line per button k (1..6): source
// SWk, weight w = 2^k %, offset w (SW1's offset also carries the -90 % idle
// level: -88 %). Released lines sum to -90 %; button k adds 2w = 4 * 2^(k-1) %.
// Single presses sit at -86, -82, -74, -58, -26 and +38 %; every combination is
// a distinct multiple-button mask (or clips at +100 %, which never decodes).
// scripts/radio_model_controls.py writes this mix into the model.
// ---------------------------------------------------------------------------
constexpr float IDLE_PCT = -90.0f;
constexpr float STEP_PCT = 4.0f;
constexpr float TOLERANCE_PCT = 1.2f;      // ~10 CRSF counts; mixer + ELRS 10-bit error < 0.5 %
constexpr float CRSF_PER_PCT = 8.192f;     // CRSF 992 +/- 819.2 for +/-100 %
constexpr int CRSF_LOW = 172, CRSF_CENTER = 992, CRSF_HIGH = 1811;
constexpr uint8_t BUTTONS = 6;
constexpr uint8_t CHANNEL = 2;             // 0-based: physical CH3 (left stick Y before this change)
constexpr uint32_t IDLE_BEFORE_PRESS_MS = 500;  // a press must start from a stable idle level
constexpr uint8_t PRESS_TICKS = 2;               // and hold its level for two 50 Hz ticks
constexpr uint32_t PRESENT_MS = 3000;            // idle seen this recently = radio model updated

enum class Level : uint8_t { Invalid = 0, Idle = 1, Button = 2, Multiple = 3 };
struct Decoded {
    Level level = Level::Invalid;
    uint8_t button = 0;   // 1..6 for Level::Button
    uint8_t mask = 0;
};

inline uint16_t encodeMask(uint8_t mask) {
    const float pct = IDLE_PCT + STEP_PCT * static_cast<float>(mask & 0x3F);
    long v = std::lround(CRSF_CENTER + pct * CRSF_PER_PCT);
    if (v < CRSF_LOW) v = CRSF_LOW;
    if (v > CRSF_HIGH) v = CRSF_HIGH;
    return static_cast<uint16_t>(v);
}
inline uint16_t encodeButton(uint8_t button) {
    return button >= 1 && button <= BUTTONS ? encodeMask(static_cast<uint8_t>(1u << (button - 1))) : encodeMask(0);
}

inline Decoded decode(uint16_t raw) {
    Decoded d;
    if (raw < CRSF_LOW || raw > CRSF_HIGH) return d;
    const float pct = (static_cast<float>(raw) - CRSF_CENTER) / CRSF_PER_PCT;
    const long m = std::lround((pct - IDLE_PCT) / STEP_PCT);
    if (m < 0 || m > 63) return d;
    if (std::fabs(pct - (IDLE_PCT + STEP_PCT * static_cast<float>(m))) > TOLERANCE_PCT) return d;
    d.mask = static_cast<uint8_t>(m);
    if (m == 0) { d.level = Level::Idle; return d; }
    if (m & (m - 1)) { d.level = Level::Multiple; return d; }
    d.level = Level::Button;
    for (uint8_t b = 0; b < BUTTONS; ++b) if (m == (1L << b)) d.button = b + 1;
    return d;
}

// Edge detector with the guards that keep an un-updated radio model (CH3 =
// throttle stick) from ever triggering a macro: a press counts only when the
// channel jumped straight from a stable idle level to one button level and
// held it; anything else latches until idle is seen again.
class Buttons {
public:
    // Returns the accepted button (1..6) once per press, else 0.
    uint8_t update(uint32_t now_ms, uint16_t raw, bool frame_valid) {
        const Decoded d = frame_valid ? decode(raw) : Decoded{};
        _held = d.level == Level::Button ? d.button : 0;
        if (d.level == Level::Idle) {
            if (!_idle) { _idle = true; _idle_since = now_ms; }
            _last_idle_ms = now_ms; _seen_idle = true;
            _candidate = 0; _count = 0; _latched = false;
            return 0;
        }
        const bool stable_idle = _idle && uint32_t(now_ms - _idle_since) >= IDLE_BEFORE_PRESS_MS;
        _idle = false;
        if (d.level != Level::Button) { _latched = true; _candidate = 0; return 0; }
        if (_latched) return 0;
        if (_candidate == 0) {
            if (!stable_idle) { _latched = true; return 0; }
            _candidate = d.button; _count = 1;
            return 0;
        }
        if (d.button != _candidate) { _latched = true; _candidate = 0; return 0; }
        if (++_count >= PRESS_TICKS) { _latched = true; return _candidate; }
        return 0;
    }
    // RC source change or loss: forget everything, require a fresh idle.
    void reset() { _idle = false; _latched = true; _candidate = 0; _count = 0; _held = 0; }
    bool present(uint32_t now_ms) const { return _seen_idle && uint32_t(now_ms - _last_idle_ms) <= PRESENT_MS; }
    uint8_t held() const { return _held; }

private:
    bool _idle = false, _latched = true, _seen_idle = false;
    uint32_t _idle_since = 0, _last_idle_ms = 0;
    uint8_t _candidate = 0, _count = 0, _held = 0;
};

// ---------------------------------------------------------------------------
// Catalogue. IDs are stable (telemetry, link, radio screen); append only.
// ---------------------------------------------------------------------------
enum class Id : uint8_t { None = 0, Jump = 1, Flip = 2, Twirl = 3, Wave = 4, Wiggle = 5, PushUps = 6 };
enum Context : uint8_t { CTX_FLAT = 1, CTX_BALANCING = 2, CTX_ON_BACK = 4 };

inline const char* name(Id id) {
    switch (id) {
    case Id::Jump: return "JUMP";
    case Id::Flip: return "FLIP";
    case Id::Twirl: return "TWIRL";
    case Id::Wave: return "WAVE";
    case Id::Wiggle: return "WIGGLE";
    case Id::PushUps: return "PUSH-UPS";
    default: return "NONE";
    }
}
inline uint8_t contexts(Id id) {
    switch (id) {
    case Id::Jump: return CTX_FLAT;
    case Id::Flip: return CTX_FLAT | CTX_ON_BACK;     // over onto its back and back; or self-right only
    case Id::Twirl: return CTX_FLAT | CTX_BALANCING;  // spin in place on the ground or standing
    case Id::Wave: return CTX_FLAT;
    case Id::Wiggle: return CTX_FLAT | CTX_BALANCING; // shimmy flat; gentle forward/back sway standing
    case Id::PushUps: return CTX_FLAT;
    default: return 0;
    }
}
inline Id fromButton(uint8_t button) {
    return button >= 1 && button <= BUTTONS ? static_cast<Id>(button) : Id::None;
}

// Results, also stable for telemetry.
enum class Result : uint8_t {
    None = 0, Done = 1, Refused = 2, AbortOperator = 3, AbortTilt = 4, AbortUnhealthy = 5,
    AbortStall = 6, Timeout = 7, AbortFell = 8, AbortPosture = 9,
};
inline const char* resultName(Result r) {
    switch (r) {
    case Result::Done: return "DONE";
    case Result::Refused: return "REFUSED";
    case Result::AbortOperator: return "STICKS";
    case Result::AbortTilt: return "TILT";
    case Result::AbortUnhealthy: return "UNSAFE";
    case Result::AbortStall: return "STALL";
    case Result::Timeout: return "TIMEOUT";
    case Result::AbortFell: return "FELL";
    case Result::AbortPosture: return "SD";
    default: return "";
    }
}

// ---------------------------------------------------------------------------
// Sequences. Arm values are "paddle-up" radians relative to the Forward
// reference: + raises both paddles (left motor +, right motor -, mirrored),
// - presses them into the floor and lifts the nose (2026-11-28 actuator map).
// Ground sticks drive the ordinary ground controller; standing sticks are the
// standing-drive pilot input. Everything here is deliberately conservative:
// none of these sequences has run on the robot yet.
// ---------------------------------------------------------------------------
constexpr float KEEP = 1e9f;          // arm value: keep the previous target
enum StepFlag : uint8_t { WAIT_ARMS = 1 };
struct Step {
    uint16_t ms;            // duration, or the timeout of a WAIT_ARMS / yaw step
    float arm_l, arm_r;     // paddle-up rad, or KEEP
    float arm_speed;        // rad/s motor speed limit for this step
    float throttle, steering;
    float yaw_deg;          // > 0: complete after this much turning (or ms)
    uint8_t flags;
};
struct Program {
    const Step* steps;
    uint8_t count;
    float tilt_max;         // flat macros: abort above this body tilt (deg)
    bool standing;          // true: sticks are standing-pilot input
};

constexpr float ARM_REACHED_RAD = 0.15f;
constexpr float RECOVER_ARM_SPEED = 2.0f;     // rad/s back to Forward after an abort
constexpr uint32_t RECOVER_MS = 3000;
constexpr uint32_t MACRO_TIMEOUT_MS = 25000;
constexpr float OPERATOR_ABORT = 0.30f;       // any stick / nudge beyond this cancels a macro
constexpr float FLAT_TILT_MIN = -15.0f;
constexpr float STALL_NM = 4.5f;
constexpr float STALL_S = 0.30f;
constexpr float JUMP_KICK_RAD = -0.9f;        // ladder up only after a supervised trial
constexpr float JUMP_KICK_SPEED = 20.0f;

namespace programs {
constexpr Step JUMP[] = {
    {600, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},                       // paddles home on the floor
    {160, JUMP_KICK_RAD, JUMP_KICK_RAD, JUMP_KICK_SPEED, 0, 0, 0, 0},  // fast kick into the floor
    {800, 0.0f, 0.0f, 10.0f, 0, 0, 0, WAIT_ARMS},                      // retract
    {500, KEEP, KEEP, 6.0f, 0, 0, 0, 0},                               // land and settle
};
constexpr Step PUSH_UPS[] = {
    {1500, 0.0f, 0.0f, 4.0f, 0, 0, 0, WAIT_ARMS},
    {1800, -0.8f, -0.8f, 2.5f, 0, 0, 0, WAIT_ARMS}, {300, KEEP, KEEP, 2.5f, 0, 0, 0, 0},
    {1800, 0.0f, 0.0f, 2.5f, 0, 0, 0, WAIT_ARMS}, {300, KEEP, KEEP, 2.5f, 0, 0, 0, 0},
    {1800, -0.8f, -0.8f, 2.5f, 0, 0, 0, WAIT_ARMS}, {300, KEEP, KEEP, 2.5f, 0, 0, 0, 0},
    {1800, 0.0f, 0.0f, 2.5f, 0, 0, 0, WAIT_ARMS}, {300, KEEP, KEEP, 2.5f, 0, 0, 0, 0},
    {1800, -0.8f, -0.8f, 2.5f, 0, 0, 0, WAIT_ARMS}, {300, KEEP, KEEP, 2.5f, 0, 0, 0, 0},
    {1800, 0.0f, 0.0f, 2.5f, 0, 0, 0, WAIT_ARMS},
};
constexpr Step WAVE[] = {
    {1200, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},
    {1000, 1.4f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS}, {600, 0.8f, 0.0f, 8.0f, 0, 0, 0, WAIT_ARMS},
    {600, 1.4f, 0.0f, 8.0f, 0, 0, 0, WAIT_ARMS}, {1000, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},
    {1000, 0.0f, 1.4f, 6.0f, 0, 0, 0, WAIT_ARMS}, {600, 0.0f, 0.8f, 8.0f, 0, 0, 0, WAIT_ARMS},
    {600, 0.0f, 1.4f, 8.0f, 0, 0, 0, WAIT_ARMS}, {1000, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},
};
constexpr Step WIGGLE_FLAT[] = {
    {1200, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},
    {250, 0.6f, 0.0f, 6.0f, 0, 0.35f, 0, 0}, {250, 0.0f, 0.6f, 6.0f, 0, -0.35f, 0, 0},
    {250, 0.6f, 0.0f, 6.0f, 0, 0.35f, 0, 0}, {250, 0.0f, 0.6f, 6.0f, 0, -0.35f, 0, 0},
    {250, 0.6f, 0.0f, 6.0f, 0, 0.35f, 0, 0}, {250, 0.0f, 0.6f, 6.0f, 0, -0.35f, 0, 0},
    {250, 0.6f, 0.0f, 6.0f, 0, 0.35f, 0, 0}, {250, 0.0f, 0.6f, 6.0f, 0, -0.35f, 0, 0},
    {1000, 0.0f, 0.0f, 6.0f, 0, 0, 0, WAIT_ARMS},
};
constexpr Step TWIRL_FLAT[] = {
    {6000, KEEP, KEEP, 6.0f, 0, 0.5f, 340.0f, 0},   // spin in place ~one turn (timeout = done)
    {600, KEEP, KEEP, 6.0f, 0, 0, 0, 0},
};
constexpr Step TWIRL_STANDING[] = {
    {9000, KEEP, KEEP, 0, 0, 0.30f, 340.0f, 0},     // standing turn; the pilot rate-limits it
    {1500, KEEP, KEEP, 0, 0, 0, 0, 0},
};
constexpr Step SWAY_STANDING[] = {
    {600, KEEP, KEEP, 0, 0.12f, 0, 0, 0}, {600, KEEP, KEEP, 0, -0.12f, 0, 0, 0},
    {600, KEEP, KEEP, 0, 0.12f, 0, 0, 0}, {600, KEEP, KEEP, 0, -0.12f, 0, 0, 0},
    {1200, KEEP, KEEP, 0, 0, 0, 0, 0},
};
}  // namespace programs

template <std::size_t N> constexpr uint8_t countOf(const Step (&)[N]) { return static_cast<uint8_t>(N); }

// Flip is a posture sequence (arm lever, src/posture.h), not a step program.
inline bool program(Id id, uint8_t context, Program& out) {
    using namespace programs;
    const bool standing = context == CTX_BALANCING;
    switch (id) {
    case Id::Jump: if (standing) return false; out = {JUMP, countOf(JUMP), 65.0f, false}; return true;
    case Id::PushUps: if (standing) return false; out = {PUSH_UPS, countOf(PUSH_UPS), 45.0f, false}; return true;
    case Id::Wave: if (standing) return false; out = {WAVE, countOf(WAVE), 20.0f, false}; return true;
    case Id::Wiggle:
        out = standing ? Program{SWAY_STANDING, countOf(SWAY_STANDING), 0, true}
                       : Program{WIGGLE_FLAT, countOf(WIGGLE_FLAT), 20.0f, false};
        return true;
    case Id::Twirl:
        out = standing ? Program{TWIRL_STANDING, countOf(TWIRL_STANDING), 0, true}
                       : Program{TWIRL_FLAT, countOf(TWIRL_FLAT), 20.0f, false};
        return true;
    default: return false;
    }
}

struct Input {
    uint32_t now_ms = 0;
    float dt = 0.02f;
    float tilt = 0, rate = 0, yaw_rate = 0;            // deg, deg/s (yaw: about gravity)
    float arm_left = 0, arm_right = 0;                 // measured absolute motor rad
    float torque_left = 0, torque_right = 0;           // Nm
    float throttle = 0, steering = 0, nudge = 0;       // operator, after deadband
    bool healthy = true;                               // RC fresh, motors/IMU OK, armed
    bool balancing = false;                            // balance controller in Balancing
};
struct Output {
    bool arms = false; float arm_left = 0, arm_right = 0, arm_speed = 0;
    bool ground = false; float ground_throttle = 0, ground_steering = 0;
    bool pilot = false; float pilot_forward = 0, pilot_turn = 0;
};

class Runner {
public:
    enum class Phase : uint8_t { Idle, Running, Recover, Finished };

    // base_*: the Forward reference (absolute motor rad) that arm values are relative to.
    bool start(Id id, uint8_t context, const Input& in, float base_left, float base_right) {
        Program p;
        if (!program(id, context, p) || !p.count) return false;
        _p = p; _id = id; _index = 0; _phase = Phase::Running; _result = Result::None;
        _base_l = base_left; _base_r = base_right;
        _target_l = in.arm_left - base_left; _target_r = -(in.arm_right - base_right);
        _speed = RECOVER_ARM_SPEED; _start_ms = in.now_ms; _stall_s = 0;
        enterStep(in.now_ms);
        return true;
    }
    // Stop now. recover: bring the arms back to Forward first (flat macros only).
    void abort(Result why, bool recover) {
        if (_phase != Phase::Running && _phase != Phase::Recover) return;
        _result = why;
        if (recover && !_p.standing) { _phase = Phase::Recover; _recover_ms = _last_ms; _target_l = _target_r = 0; _speed = RECOVER_ARM_SPEED; }
        else _phase = Phase::Finished;
    }
    Output step(const Input& in) {
        Output out;
        _last_ms = in.now_ms;
        if (_phase == Phase::Idle || _phase == Phase::Finished) return out;
        if (!in.healthy) { abort(Result::AbortUnhealthy, false); return out; }
        if (_phase == Phase::Running) checkGuards(in);
        if (_phase == Phase::Finished) return out;
        if (_phase == Phase::Recover) {
            const bool home = reached(in, 0, 0);
            if (home || uint32_t(in.now_ms - _recover_ms) >= RECOVER_MS) { _phase = Phase::Finished; return out; }
            return arms(in, out);
        }
        const Step& s = _p.steps[_index];
        const uint32_t elapsed = in.now_ms - _step_ms;
        _yaw += in.yaw_rate * in.dt;
        bool next = elapsed >= s.ms;
        if (s.flags & WAIT_ARMS) next = next || reached(in, _target_l, _target_r);
        if (s.yaw_deg > 0 && std::fabs(_yaw) >= s.yaw_deg) next = true;
        if (next) {
            if (++_index >= _p.count) { _result = Result::Done; _phase = Phase::Finished; return out; }
            enterStep(in.now_ms);
        }
        const Step& c = _p.steps[_index];
        if (_p.standing) {
            out.pilot = true; out.pilot_forward = c.throttle; out.pilot_turn = c.steering;
        } else {
            out.ground = true; out.ground_throttle = c.throttle; out.ground_steering = c.steering;
            arms(in, out);
        }
        return out;
    }
    void reset() { _phase = Phase::Idle; _id = Id::None; _result = Result::None; }

    bool active() const { return _phase == Phase::Running || _phase == Phase::Recover; }
    bool finished() const { return _phase == Phase::Finished; }
    bool standing() const { return _p.standing; }
    Id id() const { return _id; }
    Result result() const { return _result; }
    uint8_t stepIndex() const { return _index; }
    uint8_t progress() const {
        if (_phase == Phase::Finished) return 100;
        return _p.count ? static_cast<uint8_t>(100u * _index / _p.count) : 0;
    }

private:
    void enterStep(uint32_t now) {
        const Step& s = _p.steps[_index];
        _step_ms = now; _yaw = 0;
        if (s.arm_l != KEEP) _target_l = s.arm_l;
        if (s.arm_r != KEEP) _target_r = s.arm_r;
        _speed = s.arm_speed > 0 ? s.arm_speed : _speed;
    }
    bool reached(const Input& in, float l, float r) const {
        const float ml = in.arm_left - _base_l, mr = -(in.arm_right - _base_r);
        return std::fabs(ml - l) < ARM_REACHED_RAD && std::fabs(mr - r) < ARM_REACHED_RAD;
    }
    Output& arms(const Input&, Output& out) const {
        out.arms = true;
        out.arm_left = _base_l + _target_l;
        out.arm_right = _base_r - _target_r;
        out.arm_speed = _speed;
        return out;
    }
    void checkGuards(const Input& in) {
        if (std::fabs(in.throttle) > OPERATOR_ABORT || std::fabs(in.steering) > OPERATOR_ABORT
            || std::fabs(in.nudge) > OPERATOR_ABORT) { abort(Result::AbortOperator, true); return; }
        if (uint32_t(in.now_ms - _start_ms) > MACRO_TIMEOUT_MS) { abort(Result::Timeout, true); return; }
        if (_p.standing) {
            if (!in.balancing) abort(Result::AbortFell, false);
            return;
        }
        if (!std::isfinite(in.tilt) || in.tilt > _p.tilt_max || in.tilt < FLAT_TILT_MIN) {
            abort(Result::AbortTilt, true); return;
        }
        const float worst = std::fmax(std::fabs(in.torque_left), std::fabs(in.torque_right));
        _stall_s = worst > STALL_NM ? _stall_s + in.dt : 0.0f;
        if (_stall_s >= STALL_S) abort(Result::AbortStall, true);
    }

    Program _p{nullptr, 0, 0, false};
    Id _id = Id::None;
    Phase _phase = Phase::Idle;
    Result _result = Result::None;
    uint8_t _index = 0;
    uint32_t _start_ms = 0, _step_ms = 0, _recover_ms = 0, _last_ms = 0;
    float _base_l = 0, _base_r = 0, _target_l = 0, _target_r = 0, _speed = 0, _yaw = 0, _stall_s = 0;
};

}  // namespace macros
