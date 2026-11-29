#pragma once
// Posture state machine for the GX12 control scheme (docs/RADIO_CONTROLS.md):
// SA = master arm, SD = stand/lay intent, SW1-SW6 = macros (src/macros.h).
//
// Header-only, Arduino-free, pure logic (tests/test_posture.cpp). The control
// task feeds it measured state once per 50 Hz tick and applies its outputs:
// it never touches motors itself. The balance controller still owns stand-up,
// balance and lowering; posture only replaces the old CH7 select / CH11 tap
// with a requested intent, and adds the recovery steps around them:
//   flat      -> hop (fast stand-up, floor home first) -> balance
//   on back   -> self-right with the arm lever, then hop
//   propped   -> lower on the arms to flat, then hop
//   SD off    -> quick laydown (v15); bounded retries, cool-down, give up.
// Switch words: SA/SD "on" = active (switch toward the operator), "off" =
// the startup-warning position.
#include <cmath>
#include <cstdint>
#include "macros.h"

namespace posture {

// ---- Classification --------------------------------------------------------
constexpr float FLAT_DEG = 20.0f;          // |tilt| this small: resting on the wheels
constexpr float PROPPED_MAX_DEG = 70.0f;   // body raised on its arms, leaning forward
constexpr float UPRIGHT_MAX_DEG = 120.0f;  // standing on its rear end without balance
constexpr float BACK_MIN_DEG = 140.0f, BACK_MAX_DEG = 220.0f;  // unwrapped
constexpr float STILL_RATE_DPS = 10.0f;
constexpr uint32_t STILL_MS = 1000;

// ---- Recovery policy -------------------------------------------------------
constexpr uint8_t MAX_STAND_ATTEMPTS = 3;      // consecutive failed hops before giving up
constexpr uint8_t MAX_SELF_RIGHT_ATTEMPTS = 2;
constexpr uint32_t SUCCESS_MS = 5000;          // balanced this long: attempts reset
constexpr uint32_t COOLDOWN_MS = 1500;         // after a fall/abort, before classifying again
constexpr uint32_t STAND_REFUSED_MS = 400;     // balance still idle this long after a request
constexpr uint32_t LAY_RETRY_MS = 600;         // re-send the laydown request while balancing
constexpr uint32_t MACRO_READY_MS = 1000;      // balanced this long before a standing macro
constexpr float MIN_START_VOLTS = 22.0f;       // project battery stop (resting)
constexpr float STICK_NEUTRAL = 0.06f;         // CH1/CH2 within this to start a hop (pilot deadband)

// ---- Arm lever (self-right / to-back), from scripts/link_self_right.py -----
constexpr float LEVER_RATE = 0.25f;            // rad/s ramp while lifting
constexpr float LEVER_NEAR_RATE = 0.08f;       // rad/s near vertical
constexpr float LEVER_NEAR_DEG = 75.0f;        // progress at which "near" starts
constexpr float LEVER_PAUSE_DPS = 90.0f;       // ramp pauses while the body moves this fast
constexpr float LEVER_STALL_NM = 3.5f;
constexpr float LEVER_STALL_S = 0.5f;
constexpr float SELF_RIGHT_MAX_RAD = 2.8f, TO_BACK_MAX_RAD = 3.8f;
constexpr float SELF_RIGHT_LANDED_DEG = 135.0f, TO_BACK_LANDED_DEG = 150.0f;
constexpr float SELF_RIGHT_AWAY_DEG = -35.0f, TO_BACK_AWAY_DEG = -20.0f;
constexpr float LEVER_LANDED_S = 0.3f;
constexpr float LEVER_SETTLE_S = 2.0f;
constexpr float LEVER_RETURN_RATE = 0.4f;
constexpr float LEVER_RETURN_PUSH_NM = 1.2f;   // arms met the floor on return (upright)
constexpr float LEVER_RETURN_HOLD_DPS = 40.0f;
constexpr float LEVER_ARM_SPEED = 3.14159265f; // motor speed limit (the tool's slow CH5)
constexpr uint32_t LEVER_TIMEOUT_MS = 60000;

// ---- Lower on the arms (propped after a fault) -----------------------------
constexpr float LOWER_ARM_RATE = 0.5f;         // rad/s, as the tip-up fault return
constexpr float LOWER_PAUSE_DPS = 40.0f;
constexpr float LOWER_STALL_NM = 4.0f;
constexpr float LOWER_STALL_S = 0.5f;
constexpr float LOWER_RISE_DEG = 15.0f;        // body rising this much instead: stop
constexpr float LOWER_ARM_SPEED = 1.0f;
constexpr uint32_t LOWER_TIMEOUT_MS = 20000;

inline float unwrap(float tilt) { return tilt < -90.0f ? tilt + 360.0f : tilt; }

enum class Pose : uint8_t { Flat, Propped, Upright, OnBack, Unknown };
inline Pose classify(float tilt) {
    if (!std::isfinite(tilt)) return Pose::Unknown;
    if (std::fabs(tilt) <= FLAT_DEG) return Pose::Flat;
    const float u = unwrap(tilt);
    if (u > FLAT_DEG && u < PROPPED_MAX_DEG) return Pose::Propped;
    if (u >= PROPPED_MAX_DEG && u <= UPRIGHT_MAX_DEG) return Pose::Upright;
    if (u >= BACK_MIN_DEG && u <= BACK_MAX_DEG) return Pose::OnBack;
    return Pose::Unknown;
}

struct ArmFeedback {
    float tilt = 0, rate = 0;
    float arm_left = 0, arm_right = 0, torque_left = 0, torque_right = 0;  // absolute rad, Nm
};

// Mirrored arm lever. dir +1 (self-right): paddles rotate toward the body top,
// pressing the floor while it lies on its back; dir -1 (to-back): toward the
// underside, pressing the floor while flat. Offsets are from the arm positions
// at start (the tool's armed pose), so no Forward reference is needed.
class ArmLever {
public:
    enum class Phase : uint8_t { Idle, Lift, Near, Settle, Return, Done, Fault };
    void start(int dir, const ArmFeedback& f, uint32_t now) {
        _dir = dir >= 0 ? 1 : -1;
        _base_l = f.arm_left; _base_r = f.arm_right;
        _n = 0; _stall = _landed = _settle = 0; _start_ms = now;
        const float u0 = unwrap(f.tilt);
        _d0 = std::isfinite(u0) ? (_dir > 0 ? 180.0f - u0 : u0) : 0.0f;
        _phase = Phase::Lift; _reason = "";
    }
    void step(const ArmFeedback& f, uint32_t now, float dt) {
        if (_phase == Phase::Idle || _phase == Phase::Done || _phase == Phase::Fault) return;
        if (uint32_t(now - _start_ms) > LEVER_TIMEOUT_MS) { fault(f, "lever timeout"); return; }
        if (!std::isfinite(f.tilt) || !std::isfinite(f.rate)) { fault(f, "lever IMU invalid"); return; }
        const float u = unwrap(f.tilt);
        const float d = _dir > 0 ? 180.0f - u : u;   // degrees travelled toward the goal pose
        if (_phase == Phase::Lift || _phase == Phase::Near) {
            const float worst = std::fmax(std::fabs(f.torque_left), std::fabs(f.torque_right));
            _stall = worst > LEVER_STALL_NM ? _stall + dt : 0.0f;
            _landed = d >= (_dir > 0 ? SELF_RIGHT_LANDED_DEG : TO_BACK_LANDED_DEG) ? _landed + dt : 0.0f;
            if (_landed >= LEVER_LANDED_S) { _phase = Phase::Settle; _settle = 0; return; }
            if (d < std::fmin(_d0, 0.0f) + (_dir > 0 ? SELF_RIGHT_AWAY_DEG : TO_BACK_AWAY_DEG)) { fault(f, "lever moving away from goal"); return; }
            if (_stall >= LEVER_STALL_S) { fault(f, "lever arm stall"); return; }
            if (_n >= maxRad()) { fault(f, "lever limit reached"); return; }
            if (_phase == Phase::Lift && d >= LEVER_NEAR_DEG) _phase = Phase::Near;
            if (std::fabs(f.rate) <= LEVER_PAUSE_DPS) {
                _n += (_phase == Phase::Near ? LEVER_NEAR_RATE : LEVER_RATE) * dt;
                if (_n > maxRad()) _n = maxRad();
            }
            return;
        }
        if (_phase == Phase::Settle) {
            _settle += dt;
            if (_settle >= LEVER_SETTLE_S) _phase = Phase::Return;
            return;
        }
        if (_phase == Phase::Return) {
            // Arms back toward their start pose; stop where they meet the floor
            // (upright) or as soon as the body moves again.
            const float push = -f.torque_left + f.torque_right;   // paddles down: left -, right +
            if (_dir > 0 && u < 45.0f && push > LEVER_RETURN_PUSH_NM) { _phase = Phase::Done; return; }
            if (std::fabs(f.rate) > LEVER_RETURN_HOLD_DPS) { _phase = Phase::Done; return; }
            _n -= LEVER_RETURN_RATE * dt;
            if (_n <= 0) { _n = 0; _phase = Phase::Done; }
        }
    }
    float left() const { return _base_l + _dir * _n; }
    float right() const { return _base_r - _dir * _n; }
    float offset() const { return _n; }
    Phase phase() const { return _phase; }
    bool active() const { return _phase != Phase::Idle && _phase != Phase::Done && _phase != Phase::Fault; }
    bool done() const { return _phase == Phase::Done; }
    bool failed() const { return _phase == Phase::Fault; }
    const char* reason() const { return _reason; }
    void reset() { _phase = Phase::Idle; }

private:
    float maxRad() const { return _dir > 0 ? SELF_RIGHT_MAX_RAD : TO_BACK_MAX_RAD; }
    void fault(const ArmFeedback& f, const char* why) {
        // Freeze at the measured pose: never let go of a body propped on its arms.
        _base_l = f.arm_left; _base_r = f.arm_right; _n = 0;
        _phase = Phase::Fault; _reason = why;
    }
    int _dir = 1;
    float _base_l = 0, _base_r = 0, _n = 0, _stall = 0, _landed = 0, _settle = 0, _d0 = 0;
    uint32_t _start_ms = 0;
    Phase _phase = Phase::Idle;
    const char* _reason = "";
};

// Propped on its arms with the balance controller idle (e.g. a lowering fault
// held the support arms): bring both arms slowly back to the Forward reference
// so the body settles onto its wheels, exactly like the tip-up fault return.
class ArmLowering {
public:
    void start(const ArmFeedback& f, float fwd_left, float fwd_right, uint32_t now) {
        _l = f.arm_left; _r = f.arm_right; _goal_l = fwd_left; _goal_r = fwd_right;
        _start_tilt = unwrap(f.tilt); _start_ms = now; _stall = 0; _still = 0;
        _active = true; _done = _failed = false; _reason = "";
    }
    void step(const ArmFeedback& f, uint32_t now, float dt) {
        if (!_active) return;
        if (uint32_t(now - _start_ms) > LOWER_TIMEOUT_MS) { fail(f, "lowering on arms timed out"); return; }
        if (!std::isfinite(f.tilt) || unwrap(f.tilt) > _start_tilt + LOWER_RISE_DEG) { fail(f, "body rising: stop lowering"); return; }
        const float worst = std::fmax(std::fabs(f.torque_left), std::fabs(f.torque_right));
        _stall = worst > LOWER_STALL_NM ? _stall + dt : 0.0f;
        if (_stall >= LOWER_STALL_S) { fail(f, "arm stall while lowering"); return; }
        if (std::fabs(f.rate) <= LOWER_PAUSE_DPS) {
            _l = toward(_l, _goal_l, LOWER_ARM_RATE * dt);
            _r = toward(_r, _goal_r, LOWER_ARM_RATE * dt);
        }
        const bool home = std::fabs(_l - _goal_l) < 1e-3f && std::fabs(_r - _goal_r) < 1e-3f;
        _still = (std::fabs(f.tilt) <= FLAT_DEG && std::fabs(f.rate) <= STILL_RATE_DPS) ? _still + dt : 0.0f;
        if (home && _still >= 0.5f) { _active = false; _done = true; }
    }
    float left() const { return _l; }
    float right() const { return _r; }
    bool active() const { return _active; }
    bool done() const { return _done; }
    bool failed() const { return _failed; }
    const char* reason() const { return _reason; }
    void reset() { _active = _done = _failed = false; }

private:
    static float toward(float v, float goal, float step) {
        if (v < goal) return v + step > goal ? goal : v + step;
        return v - step < goal ? goal : v - step;
    }
    void fail(const ArmFeedback& f, const char* why) {
        _l = f.arm_left; _r = f.arm_right;   // hold where they are
        _active = false; _failed = true; _reason = why;
    }
    float _l = 0, _r = 0, _goal_l = 0, _goal_r = 0, _start_tilt = 0, _stall = 0, _still = 0;
    uint32_t _start_ms = 0;
    bool _active = false, _done = false, _failed = false;
    const char* _reason = "";
};

// ---- States (stable IDs for telemetry; append only) -------------------------
enum class State : uint8_t {
    Off = 0,            // SA off (or not yet armed): nothing moves
    Arming = 1,         // SA on, motors arming
    Flat = 2,           // ready / manual: ground drive, arm nudge, flat macros (label READY)
    StandingUp = 3,     // hop requested / tipping up
    Balancing = 4,      // balancing; standing drive, standing macros
    LayingDown = 5,     // quick laydown in progress
    Settling = 6,       // after a fall or abort: cool-down, then classify again
    SelfRighting = 7,   // arm lever from its back onto its wheels
    LoweringOnArms = 8, // propped on its arms: arms back to Forward
    Flipping = 9,       // FLIP macro first half: lever onto its back
    Macro = 10,         // a step-program macro runs
    OnBack = 11,        // idle on its back (SD off): FLIP, or SD on, self-rights
    Blocked = 12,       // waiting for a condition (battery, sticks, motors, SD cycle)
    GaveUp = 13,        // retries exhausted or a lever fault: hands off until SD cycles
};
inline const char* stateName(State s) {
    switch (s) {
    case State::Off: return "OFF";
    case State::Arming: return "ARMING";
    case State::Flat: return "READY";
    case State::StandingUp: return "STANDING UP";
    case State::Balancing: return "BALANCING";
    case State::LayingDown: return "LAYING DOWN";
    case State::Settling: return "SETTLING";
    case State::SelfRighting: return "SELF-RIGHTING";
    case State::LoweringOnArms: return "LOWER ON ARMS";
    case State::Flipping: return "FLIPPING";
    case State::Macro: return "MACRO";
    case State::OnBack: return "ON ITS BACK";
    case State::Blocked: return "BLOCKED";
    case State::GaveUp: return "GAVE UP";
    }
    return "?";
}

enum class Reason : uint8_t {
    None = 0, BatteryLow = 1, MotorFault = 2, ImuStale = 3, AttemptsExhausted = 4, LeverFault = 5,
    UnknownPose = 6, SticksNotCentered = 7, StandRefused = 8, RcLost = 9, CycleSd = 10,
    NeedsHelp = 11, LowerFault = 12, Rearm = 13,
};
inline const char* reasonName(Reason r) {
    switch (r) {
    case Reason::BatteryLow: return "BATTERY LOW";
    case Reason::MotorFault: return "MOTOR FAULT";
    case Reason::ImuStale: return "IMU STALE";
    case Reason::AttemptsExhausted: return "3 TRIES FAILED";
    case Reason::LeverFault: return "LEVER FAULT";
    case Reason::UnknownPose: return "ODD POSE";
    case Reason::SticksNotCentered: return "CENTER STICKS";
    case Reason::StandRefused: return "STAND REFUSED";
    case Reason::RcLost: return "RC LOST";
    case Reason::CycleSd: return "CYCLE SD";
    case Reason::NeedsHelp: return "NEEDS HELP";
    case Reason::LowerFault: return "LOWER FAULT";
    case Reason::Rearm: return "SA+SD OFF";
    default: return "";
    }
}

// Flags (telemetry byte).
enum Flag : uint8_t {
    F_STAND = 1, F_MASTER = 2, F_NEED_CYCLE = 4, F_DRIVE_RELEASED = 8,
    F_MACRO_CHANNEL = 16, F_FWD_VALID = 32, F_ARMS_OWNED = 64,
};

struct Input {
    uint32_t now_ms = 0;
    float dt = 0.02f;
    bool rc_ok = false;            // active RC source fresh (failsafe not active)
    bool master = false;           // SA (CH9) active
    bool stand = false;            // SD (CH10) active
    bool reset_edges = false;      // RC source changed this tick
    bool rearm_required = false;   // firmware rearm lock (SA and SD must be seen down)
    bool drive_armed = false, arms_armed = false, arming = false;
    bool motors_ok = false;        // all six online, no fault bits
    bool imu_ok = false;
    bool volts_fresh = false;
    float volts = 0;
    uint8_t balance = 0;           // BalanceState id: 0 idle, 1 tip-up, 2 balancing, 3 returning, 4 lowering
    float tilt = 0, rate = 0, yaw_rate = 0;
    float arm_left = 0, arm_right = 0, torque_left = 0, torque_right = 0;
    float fwd_left = 0, fwd_right = 0;
    bool fwd_valid = false;        // the Forward reference describes the floor pose
    float throttle = 0, steering = 0, nudge = 0;   // operator, after deadband
    uint8_t macro_press = 0;       // accepted button this tick (macros::Buttons)
    bool macro_channel = false;    // macro channel idle level seen recently
};

struct Output {
    bool balance_enable = false;   // replaces CH7 balance select
    bool balance_request = false;  // replaces the CH11 tap: stand-up when idle, laydown when balancing
    bool fast = true;              // hop + quick laydown
    bool arms_own = false; float arm_left = 0, arm_right = 0, arm_speed = 0;
    bool arms_release = false;     // posture stopped owning the arms this tick
    bool drive_release = false;    // keep the drive group disarmed (wheels free)
    bool ground_hold = false;      // busy: ground drive targets stay stopped
    bool ground_inject = false; float ground_throttle = 0, ground_steering = 0;
    bool pilot_inject = false; float pilot_forward = 0, pilot_turn = 0;
};

class Controller {
public:
    Output update(const Input& in) {
        Output out;
        _in = in;
        _flags = 0;
        if (in.stand) _flags |= F_STAND;
        if (in.master) _flags |= F_MASTER;
        if (in.macro_channel) _flags |= F_MACRO_CHANNEL;
        if (in.fwd_valid) _flags |= F_FWD_VALID;
        trackStill(in);

        if (!in.master) {
            stopSequences();
            _need_cycle = in.stand;        // arming with SD already on never stands
            _stand_attempts = _right_attempts = 0;
            _reason = in.rearm_required ? Reason::Rearm : Reason::None;
            set(State::Off);
            return finish(out);
        }
        // While SA is on, balance stays selected; RC loss is the firmware
        // failsafe's job, exactly as with the old CH7 switch.
        out.balance_enable = true;
        if (!in.rc_ok) {
            // Drop every posture sequence (a standing macro stops injecting
            // sticks). A standing robot rides the loss through in the balance
            // controller (stop, hold, then its own quick laydown): follow it
            // so a short stall resumes normal SD control. Anything that leaves
            // Balancing during the loss needs SD cycled before a new stand-up.
            stopSequences();
            if (in.stand && in.balance != 2) _need_cycle = true;
            if (in.balance == 2) { _reason = Reason::RcLost; set(State::Balancing); }
            else if (in.balance != 0) { _reason = Reason::RcLost; set(State::LayingDown); }
            else block(Reason::RcLost);
            return finish(out);
        }
        if (_reason == Reason::RcLost && (_state == State::Balancing || _state == State::LayingDown))
            _reason = Reason::None;
        if (in.reset_edges && in.stand) _need_cycle = true;
        if (!in.stand) {
            _need_cycle = false;
            _stand_attempts = _right_attempts = 0;
            if (_state == State::GaveUp || (_state == State::Blocked && _reason == Reason::CycleSd)) idle(out);
        }
        if (_need_cycle) _flags |= F_NEED_CYCLE;
        const bool want_stand = in.stand && !_need_cycle;
        const bool balancing = in.balance == 2;

        if (in.macro_press) onMacroPress(in.macro_press, out);

        switch (_state) {
        case State::Off:
            set(State::Arming);
            [[fallthrough]];
        case State::Arming:
            if (in.arms_armed && in.drive_armed && !in.arming) idle(out);
            else _reason = in.rearm_required ? Reason::Rearm : Reason::None;
            break;
        case State::Flat:
        case State::OnBack:
        case State::Blocked:
            idle(out);
            break;
        case State::StandingUp:
            if (balancing) { set(State::Balancing); _balanced_since = in.now_ms; break; }
            if (in.balance == 0 && since() >= STAND_REFUSED_MS) {
                if (!_left_idle) { _reason = Reason::StandRefused; settle(); }
                else settle();
            }
            if (in.balance != 0) _left_idle = true;
            break;
        case State::Balancing:
            if (!balancing) {
                if (in.balance == 0) settle();          // fell or aborted
                else if (in.balance == 4) set(State::LayingDown);
                break;
            }
            if (uint32_t(in.now_ms - _balanced_since) >= SUCCESS_MS) _stand_attempts = _right_attempts = 0;
            if (!in.stand) { set(State::LayingDown); out.balance_request = true; _last_request = in.now_ms; }
            break;
        case State::LayingDown:
            if (balancing && in.stand) { set(State::Balancing); break; }   // SD back on before the lowering committed
            if (in.balance == 0) {
                if (classify(in.tilt) == Pose::Flat) idle(out); else settle();
            } else if (balancing && uint32_t(in.now_ms - _last_request) >= LAY_RETRY_MS) {
                out.balance_request = true; _last_request = in.now_ms;   // stop phase timed out, or refused
            }
            break;
        case State::Settling:
            if (in.balance != 0) break;               // tip-up fault return still lowering it
            if (since() >= COOLDOWN_MS && _still_ms >= STILL_MS) idle(out, true);
            break;
        case State::SelfRighting:
        case State::Flipping:
            runLever(in, out);
            break;
        case State::LoweringOnArms:
            _lower.step(feedback(in), in.now_ms, in.dt);
            if (_lower.failed()) { _reason = Reason::LowerFault; set(State::GaveUp); }
            else if (_lower.done()) settle();
            else own(out, _lower.left(), _lower.right(), LOWER_ARM_SPEED);
            break;
        case State::Macro:
            runMacro(in, out, want_stand);
            break;
        case State::GaveUp:
            break;
        }
        return finish(out);
    }

    State state() const { return _state; }
    Reason reason() const { return _reason; }
    uint8_t flags() const { return _flags; }
    uint8_t standAttempts() const { return _stand_attempts; }
    macros::Id macro() const { return _state == State::Macro ? _runner.id() : (_flipping ? macros::Id::Flip : macros::Id::None); }
    macros::Id lastMacro() const { return _last_macro; }
    macros::Result lastResult() const { return _last_result; }
    const char* detail() const { return _detail; }
    bool busy() const {
        return _state == State::StandingUp || _state == State::LayingDown || _state == State::Settling
            || _state == State::SelfRighting || _state == State::LoweringOnArms || _state == State::Flipping
            || _state == State::Macro || _state == State::Arming;
    }
    // Radio/link label, at most 16 characters.
    const char* label() const {
        if ((_state == State::Blocked || _state == State::GaveUp || _state == State::Off || _state == State::Arming)
            && _reason != Reason::None)
            return reasonName(_reason);
        if (_state == State::Macro || _flipping) return macros::name(macro());
        return stateName(_state);
    }

private:
    void set(State s) {
        if (s != _state) { _state = s; _entered = _in.now_ms; }
    }
    uint32_t since() const { return _in.now_ms - _entered; }
    void block(Reason r) { _reason = r; set(State::Blocked); }
    void settle() { stopSequences(); set(State::Settling); }
    void trackStill(const Input& in) {
        _still_ms = std::fabs(in.rate) <= STILL_RATE_DPS ? _still_ms + static_cast<uint32_t>(in.dt * 1000.0f + 0.5f) : 0;
    }
    static ArmFeedback feedback(const Input& in) {
        ArmFeedback f;
        f.tilt = in.tilt; f.rate = in.rate;
        f.arm_left = in.arm_left; f.arm_right = in.arm_right;
        f.torque_left = in.torque_left; f.torque_right = in.torque_right;
        return f;
    }
    void own(Output& out, float l, float r, float speed) {
        out.arms_own = true; out.arm_left = l; out.arm_right = r; out.arm_speed = speed;
    }
    void stopSequences() {
        if (_runner.active()) { _runner.abort(macros::Result::AbortPosture, false); finishMacro(); }
        _lever.reset(); _lower.reset(); _flipping = false;
    }
    bool healthy() const { return _in.motors_ok && _in.imu_ok && _in.rc_ok; }
    bool batteryLow() const { return _in.volts_fresh && _in.volts < MIN_START_VOLTS; }
    bool sticksCentered() const {
        return std::fabs(_in.throttle) <= STICK_NEUTRAL && std::fabs(_in.steering) <= STICK_NEUTRAL;
    }
    // Common gate for anything that starts motion. Returns false and blocks.
    bool canStart(bool need_drive) {
        if (!_in.motors_ok) { block(Reason::MotorFault); return false; }
        if (!_in.imu_ok) { block(Reason::ImuStale); return false; }
        if (batteryLow()) { block(Reason::BatteryLow); return false; }
        if (!_in.arms_armed || (need_drive && !_in.drive_armed) || _in.arming) { _reason = Reason::None; set(State::Arming); return false; }
        return true;
    }

    // Decide what to do from rest. after_fall: classify a pose reached by a
    // fall/abort/lever (the only path that counts recovery attempts).
    void idle(Output& out, bool after_fall = false) {
        const Input& in = _in;
        if (in.stand && _need_cycle) { block(Reason::CycleSd); return; }
        if (!in.arms_armed || in.arming) { _reason = Reason::None; set(State::Arming); return; }
        const Pose pose = classify(in.tilt);
        const bool want_stand = in.stand && !_need_cycle;
        switch (pose) {
        case Pose::Flat:
            if (!in.drive_armed) { _reason = Reason::None; set(State::Arming); return; }
            if (!want_stand) { _reason = Reason::None; set(State::Flat); return; }
            if (_stand_attempts >= MAX_STAND_ATTEMPTS) { _reason = Reason::AttemptsExhausted; set(State::GaveUp); return; }
            if (!canStart(true)) return;
            if (!sticksCentered()) { block(Reason::SticksNotCentered); return; }
            if (_still_ms < STILL_MS / 2) { _reason = Reason::None; set(State::Flat); return; }  // let it come to rest
            ++_stand_attempts;
            _left_idle = false;
            out.balance_request = true;
            _reason = Reason::None;
            set(State::StandingUp);
            return;
        case Pose::OnBack:
            if (!want_stand) { _reason = Reason::None; set(State::OnBack); return; }
            startSelfRight(out);
            return;
        case Pose::Propped:
        case Pose::Upright:
        case Pose::Unknown:
            // Raised by the operator (CH4 nudge) is manual control. Only a fall,
            // an abort or a stand request makes posture recover from it.
            if (!after_fall && !want_stand) { _reason = Reason::None; set(State::Flat); return; }
            if (pose == Pose::Unknown) { _reason = Reason::UnknownPose; set(State::GaveUp); return; }
            if (pose == Pose::Upright || !in.fwd_valid) { _reason = Reason::NeedsHelp; set(State::GaveUp); return; }
            if (!canStart(false)) return;
            _lower.start(feedback(in), in.fwd_left, in.fwd_right, in.now_ms);
            _reason = Reason::None;
            set(State::LoweringOnArms);
            own(out, _lower.left(), _lower.right(), LOWER_ARM_SPEED);
            return;
        }
    }

    void startSelfRight(Output& out) {
        if (_right_attempts >= MAX_SELF_RIGHT_ATTEMPTS) { _reason = Reason::AttemptsExhausted; set(State::GaveUp); return; }
        if (!canStart(false)) return;
        if (_still_ms < STILL_MS) { _reason = Reason::None; set(_flipping ? State::Flipping : State::OnBack); return; }
        // Wheels free while levering (drive released); the drive re-arms after landing.
        out.drive_release = true;
        if (_in.drive_armed) { _reason = Reason::None; set(State::SelfRighting); _lever.reset(); return; }
        ++_right_attempts;
        _lever.start(+1, feedback(_in), _in.now_ms);
        _reason = Reason::None;
        set(State::SelfRighting);
        own(out, _lever.left(), _lever.right(), LEVER_ARM_SPEED);
    }

    void runLever(const Input& in, Output& out) {
        if (!healthy()) {
            _lever.reset(); _flipping = false;
            _reason = _in.imu_ok ? Reason::MotorFault : Reason::ImuStale;
            set(State::GaveUp);
            return;
        }
        const bool self_right = _state == State::SelfRighting;
        if (self_right) out.drive_release = true;
        if (self_right && !_lever.active() && !_lever.done() && !_lever.failed()) {
            // Waiting for the drive group to disarm, and for the body to be still.
            if (!in.drive_armed && _still_ms >= STILL_MS) {
                ++_right_attempts;
                _lever.start(+1, feedback(in), in.now_ms);
            } else return;
        }
        _lever.step(feedback(in), in.now_ms, in.dt);
        if (_lever.failed()) {
            _reason = Reason::LeverFault;
            own(out, _lever.left(), _lever.right(), LEVER_ARM_SPEED);   // hold the frozen pose this tick
            _flipping = false;
            set(State::GaveUp);
            _lever.reset();
            return;
        }
        if (_lever.done()) {
            _lever.reset();
            if (!self_right && _flipping) {
                // On its back: the self-right half starts once the body is still.
                set(State::SelfRighting);
                out.drive_release = true;
                return;
            }
            _flipping = false;
            settle();
            return;
        }
        own(out, _lever.left(), _lever.right(), LEVER_ARM_SPEED);
    }

    void onMacroPress(uint8_t button, Output& out) {
        const macros::Id id = macros::fromButton(button);
        _last_macro = id;
        _last_result = macros::Result::Refused;
        _detail = "not now";
        const Input& in = _in;
        const uint8_t ctx = macros::contexts(id);
        if (!healthy() || batteryLow()) { _detail = batteryLow() ? "battery low" : "not healthy"; return; }
        if (_state == State::Flat && !in.stand && (ctx & macros::CTX_FLAT)) {
            if (classify(in.tilt) != Pose::Flat) { _detail = "not flat"; return; }
            if (_still_ms < STILL_MS / 2) { _detail = "not still"; return; }
            if (id == macros::Id::Flip) {
                _flipping = true;
                _right_attempts = 0;
                _lever.start(-1, feedback(in), in.now_ms);   // drive stays armed: rear wheels hold the pivot
                set(State::Flipping);
                own(out, _lever.left(), _lever.right(), LEVER_ARM_SPEED);
                _last_result = macros::Result::None; _detail = "";
                return;
            }
            startMacro(id, macros::CTX_FLAT, out);
            return;
        }
        if (_state == State::OnBack && !in.stand && id == macros::Id::Flip) {
            if (_still_ms < STILL_MS / 2) { _detail = "not still"; return; }
            _right_attempts = 0;
            _flipping = true;   // self-right only; label FLIP
            set(State::SelfRighting);
            _last_result = macros::Result::None; _detail = "";
            return;
        }
        if (_state == State::Balancing && in.balance == 2 && (ctx & macros::CTX_BALANCING)) {
            if (uint32_t(in.now_ms - _balanced_since) < MACRO_READY_MS) { _detail = "settling"; return; }
            startMacro(id, macros::CTX_BALANCING, out);
            return;
        }
        if (ctx == macros::CTX_FLAT && _state == State::Balancing) _detail = "flat only";
        else if (_state == State::Flat && in.stand) _detail = "SD is on";
    }

    void startMacro(macros::Id id, uint8_t ctx, Output& out) {
        const macros::Input mi = macroInput(_in);
        const float base_l = _in.fwd_valid ? _in.fwd_left : _in.arm_left;
        const float base_r = _in.fwd_valid ? _in.fwd_right : _in.arm_right;
        if (!_runner.start(id, ctx, mi, base_l, base_r)) { _detail = "no program"; return; }
        _macro_standing = ctx == macros::CTX_BALANCING;
        _last_result = macros::Result::None; _detail = "";
        set(State::Macro);
        apply(_runner.step(mi), out);
    }
    static macros::Input macroInput(const Input& in) {
        macros::Input m;
        m.now_ms = in.now_ms; m.dt = in.dt;
        m.tilt = in.tilt; m.rate = in.rate; m.yaw_rate = in.yaw_rate;
        m.arm_left = in.arm_left; m.arm_right = in.arm_right;
        m.torque_left = in.torque_left; m.torque_right = in.torque_right;
        m.throttle = in.throttle; m.steering = in.steering; m.nudge = in.nudge;
        m.healthy = in.motors_ok && in.imu_ok && in.rc_ok && in.arms_armed && in.drive_armed;
        m.balancing = in.balance == 2;
        return m;
    }
    void apply(const macros::Output& m, Output& out) {
        if (m.arms) own(out, m.arm_left, m.arm_right, m.arm_speed);
        if (m.ground) { out.ground_inject = true; out.ground_throttle = m.ground_throttle; out.ground_steering = m.ground_steering; }
        if (m.pilot) { out.pilot_inject = true; out.pilot_forward = m.pilot_forward; out.pilot_turn = m.pilot_turn; }
    }
    void runMacro(const Input& in, Output& out, bool want_stand) {
        // SD changes hand control back to posture: flat macros stop when SD
        // goes up (stand), standing macros when it goes down (laydown).
        if (!_macro_standing && want_stand) _runner.abort(macros::Result::AbortPosture, true);
        if (_macro_standing && !in.stand) _runner.abort(macros::Result::AbortPosture, false);
        apply(_runner.step(macroInput(in)), out);
        if (!_runner.finished()) return;
        finishMacro();
        if (_macro_standing) {
            if (in.balance == 2) { set(State::Balancing); if (!in.stand) { set(State::LayingDown); out.balance_request = true; _last_request = in.now_ms; } }
            else settle();
        } else {
            settle();
        }
    }
    void finishMacro() {
        _last_macro = _runner.id();
        _last_result = _runner.result();
        _detail = macros::resultName(_last_result);
        _runner.reset();
    }
    Output& finish(Output& out) {
        out.ground_hold = busy() && !out.ground_inject;
        if (out.drive_release) _flags |= F_DRIVE_RELEASED;
        if (out.arms_own) _flags |= F_ARMS_OWNED;
        out.arms_release = _owned && !out.arms_own;
        _owned = out.arms_own;
        return out;
    }

    Input _in;
    State _state = State::Off;
    Reason _reason = Reason::None;
    uint32_t _entered = 0, _balanced_since = 0, _last_request = 0, _still_ms = 0;
    uint8_t _stand_attempts = 0, _right_attempts = 0, _flags = 0;
    bool _need_cycle = true, _left_idle = false, _owned = false, _flipping = false, _macro_standing = false;
    ArmLever _lever;
    ArmLowering _lower;
    macros::Runner _runner;
    macros::Id _last_macro = macros::Id::None;
    macros::Result _last_result = macros::Result::None;
    const char* _detail = "";
};

}  // namespace posture
