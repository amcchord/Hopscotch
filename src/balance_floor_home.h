#pragma once
#define BALANCE_ARM_FLOOR_HOME_V1 1
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace balance_math {

// Find the floor with both arms before a stand-up, so the Forward reference
// no longer depends on where the arms happened to be when they were armed
// (2026-11-28: after an aborted lowering the arms rested 0.2 rad above the
// floor; arming there would have shifted every tip-up/lowering target).
//
// The body must be lying flat and still. Each arm moves independently toward
// the floor ("down" = opposite the calibrated center sign) at a slow speed
// with a bounded target lead, until its own motor torque shows it pushing on
// the floor. It then eases back up until it is only resting on the floor;
// that position becomes its Forward reference, reproducing the unpowered
// rest the tip-up deltas were tuned from. (v1 used a fixed 0.05 rad backoff:
// the lever arm finished 0.02-0.03 rad short, capture fell 1-3 deg, and both
// 2026-11-28 homed stand-ups rolled away.) Positions are absolute radians.
struct FloorHomeInput {
    float tilt = 0, rate = 0;
    float arm_left = 0, arm_right = 0;
    float torque_left = 0, torque_right = 0;
    bool healthy = false;
};

struct FloorHomeConfig {
    float speed = .50f;            // rad/s target travel toward the floor
    float max_lead = .12f;         // target never leads the measured arm by more
    float max_travel = 2.2f;       // rad per arm before "floor not found"
    float contact_torque = .45f;   // Nm pushing into the floor (rest is ~0.1-0.3)
    uint32_t contact_ms = 40;      // sustained, not one noisy sample
    float release_speed = .10f;    // rad/s easing off after contact
    float release_torque = .12f;   // Nm: resting, no longer pushing (rest ~0.1)
    uint32_t release_ms = 60;
    float max_release = .15f;      // rad above contact; accept there if still loaded
    float max_abs_tilt = 15.f;     // must be lying (flat reads about -4 deg)
    float max_abs_rate = 20.f;     // deg/s
    float max_lift = 2.f;          // deg of nose rise: pushing without detecting
    uint32_t timeout_ms = 6000;
    // The Speed-mode setup just before this blocks feedback processing, so
    // the first ticks can be stale (2026-11-28: every start refused). Hold
    // still until feedback is fresh, as FastTipStart does; then require it.
    uint32_t feedback_wait_ms = 1000;
};

class ArmFloorHome {
public:
    bool active() const { return _active; }
    bool done() const { return _done; }
    bool failed() const { return _reason != nullptr; }
    const char* reason() const { return _reason; }
    float left() const { return _target[0]; }    // command targets while active
    float right() const { return _target[1]; }
    float forwardLeft() const { return _forward[0]; }   // valid once done()
    float forwardRight() const { return _forward[1]; }
    float speed() const { const FloorHomeConfig c; return c.speed; }

    // sign_left/right: copysign(1, calibrated center) = the "up" direction.
    bool start(uint32_t now, const FloorHomeInput& in, float sign_left, float sign_right,
               const FloorHomeConfig& c = {}) {
        *this = ArmFloorHome{};
        if (!finite(in) || sign_left == 0 || sign_right == 0
            || std::fabs(in.tilt) > c.max_abs_tilt || std::fabs(in.rate) > c.max_abs_rate) {
            _reason = "Floor home refused: lie flat and still";
            return false;
        }
        _active = true;
        _start_ms = now;
        _start_tilt = in.tilt;
        _down[0] = -std::copysign(1.f, sign_left);
        _down[1] = -std::copysign(1.f, sign_right);
        _start[0] = _target[0] = in.arm_left;
        _start[1] = _target[1] = in.arm_right;
        return true;
    }

    void step(uint32_t now, float dt, const FloorHomeInput& in, const FloorHomeConfig& c = {}) {
        if (!_active) return;
        if (!finite(in) || !std::isfinite(dt) || dt <= 0 || dt > .1f)
            return fail("Floor home stopped: invalid feedback");
        if (!in.healthy) {
            if (!_seen_healthy && now - _start_ms <= c.feedback_wait_ms) return; // hold still
            return fail("Floor home stopped: stale feedback or disarmed");
        }
        _seen_healthy = true;
        if (std::fabs(in.tilt) > c.max_abs_tilt || std::fabs(in.rate) > c.max_abs_rate
            || in.tilt > _start_tilt + c.max_lift)
            return fail("Floor home stopped: body moved");
        if (now - _start_ms > c.timeout_ms) return fail("Floor home timeout");
        const float measured[2] = {in.arm_left, in.arm_right};
        const float torque[2] = {in.torque_left, in.torque_right};
        for (int i = 0; i < 2; ++i) {
            if (_found[i]) continue;
            const float push = torque[i]*_down[i];
            if (_contact[i]) {   // ease off until only resting on the floor
                _release_ms[i] = push <= c.release_torque ? _release_ms[i] + dt*1000 : 0;
                const float lifted = (_contact_pos[i] - measured[i])*_down[i];
                if (_release_ms[i] + .01f >= c.release_ms || lifted >= c.max_release) {
                    _found[i] = true;
                    _forward[i] = measured[i];
                    _target[i] = _forward[i];
                    continue;
                }
                const float goal = _contact_pos[i] - _down[i]*c.max_release;
                const float next = _target[i] + std::max(-c.release_speed*dt,
                                                         std::min(c.release_speed*dt, goal - _target[i]));
                _target[i] = std::max(measured[i] - c.max_lead, std::min(measured[i] + c.max_lead, next));
                continue;
            }
            _contact_ms[i] = push >= c.contact_torque ? _contact_ms[i] + dt*1000 : 0;
            if (_contact_ms[i] + .01f >= c.contact_ms) {
                _contact[i] = true;
                _contact_pos[i] = measured[i];
                _target[i] = measured[i];   // stop pressing; release starts next tick
                continue;
            }
            if ((measured[i] - _start[i])*_down[i] >= c.max_travel)
                return fail("Floor home: floor not found");
            const float goal = _start[i] + _down[i]*c.max_travel;
            const float next = _target[i] + std::max(-c.speed*dt, std::min(c.speed*dt, goal - _target[i]));
            _target[i] = std::max(measured[i] - c.max_lead, std::min(measured[i] + c.max_lead, next));
        }
        if (_found[0] && _found[1]) { _active = false; _done = true; }
    }

private:
    bool _active = false, _done = false, _seen_healthy = false;
    bool _found[2] = {false, false}, _contact[2] = {false, false};
    float _contact_pos[2] = {0, 0}, _release_ms[2] = {0, 0};
    float _down[2] = {0, 0}, _start[2] = {0, 0}, _target[2] = {0, 0}, _forward[2] = {0, 0};
    float _contact_ms[2] = {0, 0};
    float _start_tilt = 0;
    uint32_t _start_ms = 0;
    const char* _reason = nullptr;
    static bool finite(const FloorHomeInput& i) {
        return std::isfinite(i.tilt) && std::isfinite(i.rate) && std::isfinite(i.arm_left)
            && std::isfinite(i.arm_right) && std::isfinite(i.torque_left) && std::isfinite(i.torque_right);
    }
    void fail(const char* reason) { _reason = reason; _active = false; _done = false; }
};
} // namespace balance_math
