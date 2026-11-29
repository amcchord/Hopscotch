#pragma once
#define BALANCE_LOWER_FORWARD_PREPARE_V5 1
#define BALANCE_LOWER_FAST_RETURN_V10 1
#define BALANCE_LOWER_HANDOFF_SETTLE_V14 1
#define BALANCE_LOWER_PRECOMMIT_CANCEL_V16 1
#define BALANCE_LOWER_REBOUND_HOLD_V17 1
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace balance_math {

// Experimental forward fall and arm catch. Angles are body tilt (larger is
// backward); arm positions are offsets from calibrated flat Forward. Negative
// center-axis travel places the arms physically forward when standing.
// Preserve exported v1 phase numbers; 9 now initiates a fall, 10 awaits catch.
enum class LowerPhase : uint8_t {
    Idle, Stopping, Reaching, Descending, GroundHold, Retracting, Canceling,
    Complete, Fault, Committing, Catching
};

struct LowerInput {
    float tilt = 0, rate = 0, error = 0;
    float wheel_left = 0, wheel_right = 0;
    float arm_left = 0, arm_right = 0;
    float velocity_left = 0, velocity_right = 0;
    float torque_left = 0, torque_right = 0;
    bool healthy = false;      // armed, fresh IMU and motor feedback, no motor fault
    bool operator_ok = true;   // fresh pilot frame with both arm switches HIGH
    // Lying-flat tilt measured at this stand-up's floor home (floor slope,
    // carpet). "Flat" is judged relative to it, bounded to +/-8 deg. 2026-11-28
    // sigloss-2: lying at -5.5 deg on carpet failed the absolute 5 deg check
    // and ended a good laydown in lower_retract_timeout.
    float flat_ref = 0;
};

struct LowerConfig {
    float prepare_rad = 1.75f, prepare_speed = 4.0f;
    float moving_handoff_rad = 1.60f;
    float catch_rad = 1.85f, catch_speed = 2.0f;
    // Normal mode preserves the successful v9 supported return and landing.
    float lower_speed = .24f, retract_speed = .30f;
    // CH6 fast mode accelerates only confirmed support, then tapers near floor.
    // v15 quick laydown (Austin, 2026-11-28: "once the arms touch the ground
    // we lift them up pretty quickly"). CH6 HIGH yields at the first measured
    // contact instead of waiting for a confirmed two-arm dwell (the rigid
    // catch bounced: rebounds up to 43 deg/s), then returns the arms fast so
    // the body rides down on them; tapers to normal between 20 and 5 deg.
    // Offline model (329 cases): 2.5 and 1.6 rad/s let the body pass the
    // 100/120 deg/s guards in 12 sweep variants; 1.2 rad/s adds no failures,
    // peaks at 76 deg/s and reaches flat 1.9 s after the catch (normal ~7 s).
    // Robot (quick22, 4/4 complete): body peaked ~100 deg/s at 1.2 rad/s and the
    // 70 deg/s easing stalled the arms (81 -> 20 deg took 1.75 s, 34 deg/s mean).
    float fast_lower_speed = 1.20f, fast_motor_speed = 2.25f, fast_descent_rate = 110.f;
    float fast_target_lead = .12f;
    uint32_t fast_blend_ms = 150;
    float fast_abort_rate = 150.f;      // body rate limit while descending fast
    float fast_free_fall_rate = 140.f;  // this fast for 100 ms: support lost
    uint32_t fast_calm_ms = 250;        // quick mode settles before deploying faster
    float fast_taper_hi = 15.f, fast_taper_lo = 4.f;   // deg: blend back to normal
    float catch_return_speed = .50f;
    float one_arm_return = .06f;
    float max_target_lead = .24f;
    float contact_torque = .40f;
    float launch_accel = 2.0f, launch_speed = 2.0f; // rear rad/s^2 and rad/s
    // v14: 3 -> 8 rad/s^2. 2026-11-28 lowerings: successful catches met the
    // floor with the rear wheels at 2.6-3.9 rad/s (mean 3.3), failures at
    // 3.4-5.6 (mean 4.4); at 3 rad/s^2 the coast kept driving the base under
    // the caught body for ~1.5 s and pushed it back up (rebound 15-33 deg/s
    // -> lower_wrong_direction / lower_motion_limit, 7 of 16).
    float wheel_stop_accel = 8.f;
    float forward_drop = 1.f, forward_rate = 2.f, launch_rate = 6.f;
    float calm_wheel = .65f, calm_rate = 4, calm_error = 2;
    float descent_rate = 12, abort_rate = 65, abort_wheel = 6;
    // v14: the upright controller hands off while each RS05 speed loop is
    // still converging on its last command. Physical 2026-11-28 run 2 read
    // 5.61 -> 6.08 rad/s one tick after commit (run 1: 5.28 -> 5.70, then
    // 4.81). Within the settle window only a hard ceiling or a sustained
    // overspeed aborts; afterwards abort_wheel applies immediately again.
    float handoff_wheel_abs = 7.5f;
    uint32_t handoff_settle_ms = 200, handoff_overspeed_ms = 60;
    // v14: Bluetooth link frames exceed the 100 ms pilot freshness in ~0.2 %
    // of samples (max 143 ms seen); one such tick ended a 2026-11-28 descent.
    // Hardware health stays immediate; operator input may lapse this long,
    // inside the 300 ms link-loss failsafe that hard-aborts balance anyway.
    uint32_t operator_stale_ms = 200;
    uint32_t prepare_rate_ms = 40;   // two 50 Hz ticks beyond the preparation rate limits
    // v14: 100 -> 40 ms. After a hop the arms are already at -1.60 rad and
    // moving at 3.3 rad/s at commit, so they meet the floor ~100 ms later;
    // 5 of 6 hybrid22 lowerings saw that impact inside the blind window and
    // aborted on the rebound as unsupported. Load still needs arm > 1.5 rad,
    // >= 0.4 Nm and a decelerating fall.
    uint32_t first_load_delay_ms = 40;
    uint32_t rebound_confirm_ms = 40;   // unsupported catch rebound must last two ticks
    float flat_angle = 5, flat_rate = 5;
    uint32_t calm_ms = 500, contact_ms = 80, flat_ms = 600;
    uint32_t stop_timeout_ms = 14000, prepare_timeout_ms = 2000;
    uint32_t launch_timeout_ms = 1800, catch_timeout_ms = 2500;
    uint32_t impact_settle_ms = 300;
    float impact_confirm_rate = 20.f, impact_confirm_rebound = 1.5f;
    uint32_t descent_timeout_ms = 20000, retract_timeout_ms = 6000;
    uint32_t progress_timeout_ms = 3000;
    // v16: a fault before commit no longer drops an upright, balancing robot.
    // 2026-11-28 sigloss-4: settled 2 s, then the body tipped back at +33/+43
    // deg/s as the arms deployed (lower_prepare_disturbed) and the hard abort
    // let it fall; 8 of 10 reaches that night stayed within the limits. The
    // upright controller still owns the wheels until commit, so Reaching
    // returns the arms to where they rested at a bounded speed instead and
    // ends Complete + canceled(); the controller keeps balancing.
    float cancel_speed = 1.0f;          // rad/s: target ramp and motor limit
    uint32_t cancel_timeout_ms = 4000;  // arms not back by then: fault
    // v16b (2026-11-29 drive-s075b): only a BACKWARD disturbance early in the
    // reach cancels. Late in the reach the body is already departing forward
    // with the arms out: a wheel-limit fault at 1.67 rad canceled, the setpoint
    // cap was released (85.5 -> 91 deg target), and the upright controller ran
    // the robot forward at 26 rad/s for ~1.2 m before it fell (bailout). Forward
    // faults, wheel limits and reaches past this travel abort as before v16
    // (the robot drops onto the deployed arms); the cap stays while canceling.
    float cancel_max_reach = 1.0f;      // rad of arm travel from rest
    float cancel_abort_wheel = 8.f, cancel_abort_error = 6.f;   // chasing the body: abort
    // v17: once supported, the arms return only while the body is within this
    // much of the lowest tilt it has reached on them. 2026-11-29 sigloss-5
    // (quick): first contact at 80.3 deg, the body bounced off the arms back
    // to 86.4 deg (+49 deg/s), and the arms resumed returning as soon as it
    // fell again (rate <= 4 deg/s), 0.33 rad farther away, so it fell
    // unsupported to -151 deg/s (lower_motion_limit at 65.7 deg). Every quick
    // laydown that night rebounded 16-49 deg/s and then fell at -101..-151.
    // Only well above the floor: near flat the arm geometry itself raises the
    // body a few degrees (offline model: 30 of 329 cases stalled at ~9 deg).
    float rebound_hold_deg = 1.5f, rebound_hold_min_tilt = 45.f;
};

struct LowerWheelOutput { float value; bool fault; };
inline LowerWheelOutput lowerWheelCommand(float command, uint32_t owner_age_ms) {
    if (!std::isfinite(command) || owner_age_ms > 100 || std::fabs(command) > 6.0f)
        return {0, true};
    return {command, false};
}

class BalanceLower {
public:
    LowerPhase phase() const { return _phase; }
    bool active() const { return _phase != LowerPhase::Idle && _phase != LowerPhase::Complete && _phase != LowerPhase::Fault; }
    bool committed() const { return _committed; } // owns wheels, even before catch
    bool fast() const { return _fast; }
    bool supported() const { return _supported; } // catch observed, not just commanded
    bool canceled() const { return _canceled; }   // pre-commit fault: arms returned, still upright
    bool overridesArms() const { return active() && _phase != LowerPhase::Stopping; }
    float left() const { return _left; }
    float right() const { return _right; }
    float wheelCommand() const { return _wheel_command; }
    float preparationSetpoint(float ordinary) const {
        return _phase == LowerPhase::Reaching || _phase == LowerPhase::Canceling
            ? std::min(ordinary, _prepare_tilt) : ordinary;
    }
    float armSpeed() const {
        const LowerConfig c;
        if (_phase == LowerPhase::Reaching) return c.prepare_speed;
        if (_phase == LowerPhase::Canceling) return c.cancel_speed;
        if (_phase == LowerPhase::Descending)
            return c.retract_speed + _return_blend*(c.fast_motor_speed-c.retract_speed);
        return _phase == LowerPhase::Committing || _phase == LowerPhase::Catching
            ? ((_left_touched || _right_touched) ? c.catch_return_speed : (_probing ? .5f : c.catch_speed))
            : c.retract_speed;
    }
    const char* reason() const { return _reason; }
    void reset() { *this = BalanceLower{}; }

    bool request(uint32_t now, const LowerInput& in, float center_left, float center_right, bool fast = false) {
        if (active() || !valid(in) || !in.healthy || !in.operator_ok
            || !std::isfinite(center_left) || !std::isfinite(center_right)
            || center_left * center_right >= 0
            || std::fabs(center_left) < 1 || std::fabs(center_left) > 2.5f
            || std::fabs(center_right) < 1 || std::fabs(center_right) > 2.5f
            || in.tilt < 65 || in.tilt > 105) return false;
        reset();
        _fast = fast; // Latched only on an accepted request; RC changes cannot alter a fall.
        _sign_left = std::copysign(1.f, center_left);
        _sign_right = std::copysign(1.f, center_right);
        _left = in.arm_left; _right = in.arm_right;
        enter(LowerPhase::Stopping, now);
        return true;
    }

    void step(uint32_t now, float dt, const LowerInput& in, const LowerConfig& c = {}) {
        if (!active()) return;
        if (!valid(in) || !in.healthy || !std::isfinite(dt) || dt <= 0 || dt > .1f) {
            fail("lower_invalid_feedback"); return;
        }
        _operator_stale_ms = in.operator_ok ? 0 : _operator_stale_ms+dt*1000;
        if (_operator_stale_ms+.01f >= c.operator_stale_ms) { fail("lower_operator_stale"); return; }
        const float wheel_peak = std::max(std::fabs(in.wheel_left), std::fabs(in.wheel_right));
        _wheel_over_ms = _committed && wheel_peak > c.abort_wheel ? _wheel_over_ms+dt*1000 : 0;
        const bool handoff_settling = _committed && now-_committed_ms <= c.handoff_settle_ms;
        const bool wheel_limit = _committed && (handoff_settling
            ? wheel_peak > c.handoff_wheel_abs || _wheel_over_ms+.01f >= c.handoff_overspeed_ms
            : wheel_peak > c.abort_wheel);
        const float rate_limit = _fast && _phase == LowerPhase::Descending ? c.fast_abort_rate : c.abort_rate;
        if (in.tilt < -12 || in.tilt > 115 || std::fabs(in.rate) > rate_limit || wheel_limit) {
            // Before commit the upright controller still balances (its own
            // limits apply): cancel. While canceling, leave it to them.
            if (_committed) { fail("lower_motion_limit"); return; }
            if (_phase == LowerPhase::Stopping) { cancel("lower_motion_limit", now); return; }
            if (_phase == LowerPhase::Reaching) {
                if (!cancelable(in, in.rate > 0 || in.tilt > _prepare_tilt)) { fail("lower_motion_limit"); return; }
                cancel("lower_motion_limit", now);
            }
        }
        // Do not continue a fall with either wheel persistently moving
        // opposite to the requested coast. Allow normal motor reversal lag.
        const bool opposite_wheel = _committed && now-_committed_ms >= 150
            && std::fabs(_wheel_command) > .3f
            && ((in.wheel_left*_wheel_command < 0 && std::fabs(in.wheel_left) > .25f)
                || (in.wheel_right*_wheel_command < 0 && std::fabs(in.wheel_right) > .25f));
        _wheel_opposite_ms = opposite_wheel ? _wheel_opposite_ms+dt*1000 : 0;
        if (_wheel_opposite_ms >= 100) { fail("lower_wheel_direction"); return; }
        const bool calm = std::fabs(in.rate) <= c.calm_rate
            && std::fabs(in.error) <= c.calm_error
            && std::fabs(in.wheel_left) <= c.calm_wheel
            && std::fabs(in.wheel_right) <= c.calm_wheel;
        const float flat_ref = std::isfinite(in.flat_ref) ? std::max(-8.f, std::min(8.f, in.flat_ref)) : 0.f;
        const bool flat = std::fabs(in.tilt - flat_ref) <= c.flat_angle
            && std::fabs(in.rate) <= c.flat_rate
            && std::fabs(in.wheel_left) <= c.calm_wheel
            && std::fabs(in.wheel_right) <= c.calm_wheel;
        const uint32_t elapsed = now - _phase_ms;
        switch (_phase) {
        case LowerPhase::Stopping:
            _left = in.arm_left; _right = in.arm_right;
            if (confirmed(calm, dt, _fast ? c.fast_calm_ms : c.calm_ms)) {
                _prepare_tilt = in.tilt;
                _rest_left = _left; _rest_right = _right;   // where a cancel returns the arms
                enter(LowerPhase::Reaching, now);
            }
            else if (elapsed > c.stop_timeout_ms) finish("lower_stop_timeout");
            break;
        case LowerPhase::Reaching: {
            // Begin forward departure as the arms deploy: the controller caps
            // the body target at the measured starting tilt instead of moving
            // it 4.46 degrees backward with the old arm schedule. Advance
            // promptly and hand off while moving; do not wait upright at rest.
            // v14: the 6 ms lowering rate filter carries arm/wheel vibration
            // (2026-11-28 trial 5: -29, -24, -6, +15.1 deg/s in 60 ms). A rate
            // limit must hold for c.prepare_rate_ms; a real backward excursion
            // is still caught at once by the tilt check, as are error/wheels.
            _prepare_rate_ms = (in.rate > 15 || in.rate < -35) ? _prepare_rate_ms+dt*1000 : 0;
            _prepare_back_ms = in.rate > 15 ? _prepare_back_ms+dt*1000 : 0;
            if (in.tilt > _prepare_tilt+1.5f || _prepare_rate_ms+.01f >= c.prepare_rate_ms
                || std::fabs(in.error) > 5
                || std::fabs(in.wheel_left) > 6 || std::fabs(in.wheel_right) > 6) {
                // Backward only (tilt, sustained backward rate or a backward
                // error) and wheels within limits; anything else aborts.
                const bool backward = (in.tilt > _prepare_tilt+1.5f || _prepare_back_ms+.01f >= c.prepare_rate_ms
                                       || in.error < -5)
                    && std::fabs(in.wheel_left) <= 6 && std::fabs(in.wheel_right) <= 6;
                if (cancelable(in, backward)) cancel("lower_prepare_disturbed", now);
                else fail("lower_prepare_disturbed");
                break;
            }
            if (in.rate <= c.calm_rate) {
                _left = approach(_left, -_sign_left*c.prepare_rad, in.arm_left, c.prepare_speed*dt, c.max_target_lead);
                _right = approach(_right, -_sign_right*c.prepare_rad, in.arm_right, c.prepare_speed*dt, c.max_target_lead);
            }
            const bool ready = std::fabs(in.arm_left + _sign_left*c.prepare_rad) < .04f
                && std::fabs(in.arm_right + _sign_right*c.prepare_rad) < .04f;
            // The v5 trial was already falling forward while upright PD drove
            // a wheel past 6 rad/s waiting for the final arm travel.
            // Once both arms provide useful reach and departure is measured,
            // release upright control; finish placing the catch during flight.
            const bool departing = in.arm_left*_sign_left <= -c.moving_handoff_rad
                && in.arm_right*_sign_right <= -c.moving_handoff_rad
                && in.velocity_left*_sign_left <= -.30f
                && in.velocity_right*_sign_right <= -.30f
                && std::fabs(in.torque_left) < c.contact_torque
                && std::fabs(in.torque_right) < c.contact_torque
                && in.tilt <= _prepare_tilt-c.forward_drop*.5f
                && in.rate <= -c.forward_rate;
            if (ready || departing) {
                _launch_tilt = in.tilt;
                _wheel_command = (in.wheel_left + in.wheel_right)*.5f;
                _committed = true; _committed_ms = now;
                _peak_fall_rate = std::min(0.f, in.rate);
                enter(LowerPhase::Committing, now);
            } else if (elapsed > c.prepare_timeout_ms) {
                if (cancelable(in, true)) cancel("lower_prepare_timeout", now);
                else fail("lower_prepare_timeout");
            }
            break;
        }
        case LowerPhase::Canceling:
            _wheel_command = 0;
            if (std::fabs(in.wheel_left) > c.cancel_abort_wheel || std::fabs(in.wheel_right) > c.cancel_abort_wheel
                || std::fabs(in.error) > c.cancel_abort_error) { fail("lower_cancel_unstable"); break; }
            _left = approach(_left, _rest_left, in.arm_left, c.cancel_speed*dt, c.max_target_lead);
            _right = approach(_right, _rest_right, in.arm_right, c.cancel_speed*dt, c.max_target_lead);
            if (at(_left, _rest_left) && at(_right, _rest_right)
                && std::fabs(in.arm_left - _rest_left) < .06f && std::fabs(in.arm_right - _rest_right) < .06f) {
                _phase = LowerPhase::Complete;   // keeps the cancel reason
            } else if (elapsed > c.cancel_timeout_ms) fail("lower_cancel_timeout");
            break;
        case LowerPhase::Committing:
        case LowerPhase::Catching: {
            // Upright PD/position PI no longer own the wheels. A bounded rear
            // acceleration starts the forward fall; arm motion simultaneously
            // positions the catch. Stop accelerating once forward motion is
            // measured. Preserve that small wheel speed until support catches
            // the body instead of abruptly braking it back upright.
            _peak_fall_rate = std::min(_peak_fall_rate, in.rate);
            if (!_catch_started) {
                _catch_started = true; _catch_start_ms = now;
            }
            if (_phase == LowerPhase::Committing) {
                if (in.rate > -c.launch_rate)
                    _wheel_command = toward(_wheel_command, -c.launch_speed, c.launch_accel*dt);
                if (in.tilt <= _launch_tilt-c.forward_drop && in.rate <= -c.forward_rate
                    && in.arm_left*_sign_left <= -1.8f && in.arm_right*_sign_right <= -1.8f)
                    enter(LowerPhase::Catching, now);
                else if (elapsed > c.launch_timeout_ms) { fail("lower_no_forward_fall"); break; }
            }
            const bool seek_load = _catch_started && now - _catch_start_ms >= c.first_load_delay_ms
                && (_left_touched || _right_touched
                    || (_peak_fall_rate < -c.forward_rate && in.rate > _peak_fall_rate+1.f
                        && in.tilt < _prepare_tilt-c.forward_drop*.5f)); // reject free-arm inertia
            const bool left_load = seek_load && loaded(in.arm_left, in.velocity_left, in.torque_left, _sign_left, c);
            const bool right_load = seek_load && loaded(in.arm_right, in.velocity_right, in.torque_right, _sign_right, c);
            // On first impact reverse BOTH arms toward calibrated Forward.
            // V3 stopped after only 0.06 rad and waited for stationary arms;
            // the physical robot instead needed this return to continue.
            if ((left_load || right_load) && !_left_touched && !_right_touched) {
                _left = in.arm_left;
                _right = in.arm_right;
                _touch_left = in.arm_left; _touch_right = in.arm_right;
                _impact_ms = now;
                _impact_min_tilt = in.tilt;
            }
            if (_left_touched || _right_touched)
                _impact_min_tilt = std::min(_impact_min_tilt, in.tilt);
            const bool had_both_contacts = _left_touched && _right_touched;
            if (left_load) _left_touched = true;
            if (right_load) _right_touched = true;
            if (!had_both_contacts && _left_touched && _right_touched)
                _both_contact_ms = now;
            if (_left_touched && std::fabs(in.torque_left) >= c.contact_torque*.5f) _left_support_ms = now;
            if (_right_touched && std::fabs(in.torque_right) >= c.contact_torque*.5f) _right_support_ms = now;
            if ((_left_touched || _right_touched) && _phase == LowerPhase::Committing
                && in.tilt <= _launch_tilt-c.forward_drop*.5f && _peak_fall_rate < -c.forward_rate)
                enter(LowerPhase::Catching, now); // real early contact need not reach 1.8 rad
            // Quick laydown yields once BOTH arms bear load: one confirmed
            // (>= 0.4 Nm) and the other at least half that, past 1.5 rad.
            // A single loaded arm keeps the confirmed catch (and its faults).
            const bool left_partial = in.arm_left*_sign_left < -1.5f
                && std::fabs(in.torque_left) >= c.contact_torque*.5f;
            const bool right_partial = in.arm_right*_sign_right < -1.5f
                && std::fabs(in.torque_right) >= c.contact_torque*.5f;
            const bool both_bearing = (_left_touched && (_right_touched || right_partial))
                || (_right_touched && left_partial);
            if (_fast && both_bearing && _peak_fall_rate < -c.forward_rate
                && in.tilt <= _launch_tilt-c.forward_drop*.5f) {
                // Quick laydown: yield at the first two-arm contact.
                _supported = true;
                _left = in.arm_left; _right = in.arm_right;
                _progress_tilt = in.tilt; _progress_ms = now;
                _ride_min_tilt = in.tilt;
                enter(LowerPhase::Descending, now);
                break;
            }
            if (_catch_started && !_left_touched && !_right_touched) {
                // Park short of the v4 impact pose. Only probe farther, slowly,
                // after the body has moved six degrees forward.
                _probing = _probing || in.tilt < _prepare_tilt-6.f;
                const float catch_goal = _probing ? 2.4f : c.catch_rad;
                const float catch_speed = _probing ? .5f : c.catch_speed;
                _left = approach(_left, -_sign_left*catch_goal, in.arm_left, catch_speed*dt, c.max_target_lead);
                _right = approach(_right, -_sign_right*catch_goal, in.arm_right, catch_speed*dt, c.max_target_lead);
            }
            // A measured loaded impact can briefly reverse body rate before
            // the motor reverses. Keep returning rather than freeze upright.
            // Never excuse an unsupported rebound, backward displacement, the
            // global motion limits or an impact that does not settle promptly.
            const bool recent_support = _left_touched && _right_touched
                && now - _left_support_ms <= 60 && now - _right_support_ms <= 60;
            // First independently observed two-arm contact starts the bounded
            // wheel stop. Waiting for a perfectly quiet supported pose kept
            // the v6 trial coasting through repeated impacts.
            if (_left_touched && _right_touched)
                _wheel_command = toward(_wheel_command, 0, c.wheel_stop_accel*dt);
            const bool settling_impact = recent_support && now - _impact_ms <= c.impact_settle_ms
                && _peak_fall_rate < -c.forward_rate && in.tilt < _launch_tilt-c.forward_drop*.5f;
            // v14: the impact's own bounce (2026-11-28: -46, -22, -2, +8, +12.2
            // deg/s on the 6 ms filter) must persist 40 ms before it counts as
            // an unsupported rebound; backward tilt still aborts at once.
            _rebound_ms = (in.rate > 12 && !settling_impact) ? _rebound_ms+dt*1000 : 0;
            if (in.tilt > _launch_tilt + 2 || _rebound_ms+.01f >= c.rebound_confirm_ms) {
                fail("lower_wrong_direction"); break;
            }
            if (_left_touched || _right_touched) {
                // Reverse immediately; subsequently ease off as forward fall
                // approaches the descent-rate limit instead of withdrawing
                // support faster than the body can follow.
                const float scale = now == _impact_ms ? 1.f
                    : std::max(0.f, std::min(1.f, (in.rate+c.descent_rate)/c.descent_rate));
                const float step = c.catch_return_speed*scale*dt;
                // One arm alone only permits the original small softening
                // budget. Both independent contacts unlock the full return.
                const bool both_touched = _left_touched && _right_touched;
                _left = approach(_left, both_touched ? 0 : _touch_left+_sign_left*c.one_arm_return,
                                 in.arm_left, step, c.max_target_lead);
                _right = approach(_right, both_touched ? 0 : _touch_right+_sign_right*c.one_arm_return,
                                  in.arm_right, step, c.max_target_lead);
            }
            // Return motion is intentional; requiring zero arm velocity here
            // would prevent support confirmation throughout a successful return.
            // Rocking contact briefly unloads either arm during reversal.
            // Require each independent support observation within 60 ms over
            // the full dwell; a one-off impact cannot pass an 80 ms dwell.
            // V8 caught both arms, but a 17deg/s, <1deg loaded rebound
            // repeatedly reset the 80ms dwell. Permit that brief rocking only
            // inside the existing impact window and measured excursion bound.
            // High/large/late rebounds cannot use this confirmation path.
            const bool bounded_rebound = settling_impact
                && in.rate <= c.impact_confirm_rate
                && in.tilt <= _impact_min_tilt+c.impact_confirm_rebound;
            const bool caught = recent_support
                && in.tilt <= _launch_tilt-c.forward_drop*.5f
                && in.velocity_left*_sign_left >= -.10f && in.velocity_right*_sign_right >= -.10f
                && in.velocity_left*_sign_left <= c.catch_return_speed+.20f
                && in.velocity_right*_sign_right <= c.catch_return_speed+.20f
                && in.rate >= -c.descent_rate && (in.rate <= 12.f || bounded_rebound)
                && _peak_fall_rate < -c.forward_rate;
            if (confirmed(caught, dt, c.contact_ms)
                && now - _both_contact_ms >= c.contact_ms) {
                _supported = true;
                _left = in.arm_left; _right = in.arm_right;
                _progress_tilt = in.tilt; _progress_ms = now;
                _ride_min_tilt = in.tilt;
                enter(LowerPhase::Descending, now);
            } else if (now - _committed_ms > c.catch_timeout_ms || in.tilt < 40) {
                fail("lower_missed_catch");
            }
            break;
        }
        case LowerPhase::Descending: {
            // Keep the demonstrated catch unchanged. Build speed over 600 ms
            // after support, then taper to normal between 20 and 5 degrees.
            _return_blend = _fast
                ? std::min(1.f, float(elapsed)/c.fast_blend_ms)
                    * std::max(0.f, std::min(1.f, (in.tilt-c.fast_taper_lo)/(c.fast_taper_hi-c.fast_taper_lo)))
                : 0.f;
            float return_speed = c.lower_speed + _return_blend*(c.fast_lower_speed-c.lower_speed);
            const float descent_rate = c.descent_rate + _return_blend*(c.fast_descent_rate-c.descent_rate);
            // Low measured torque does not prove lost contact: v12 parked on
            // the arms with almost zero holding torque. Keep the proven normal
            // return while calm; pause a fast fall without measured support.
            // Ease the fast target and bound travel pending after a pause.
            if (_fast) {
                // Yielding arms read little torque while the body follows them
                // down; only ease off as the fall approaches the pause rate.
                return_speed *= std::max(0.f, std::min(1.f,
                    (in.rate+descent_rate)/(descent_rate*.4f)));
            }
            const float lead = _fast ? c.fast_target_lead : c.max_target_lead;
            _wheel_command = toward(_wheel_command, 0, c.wheel_stop_accel*dt);
            if (flat) { enter(LowerPhase::GroundHold, now); break; }
            _support_lost_ms = _fast
                ? (in.tilt > 15 && in.rate < -c.fast_free_fall_rate ? _support_lost_ms + dt*1000 : 0)
                : (in.tilt > 15 && in.rate < -25
                   && (std::fabs(in.torque_left) < c.contact_torque*.5f || std::fabs(in.torque_right) < c.contact_torque*.5f)
                   ? _support_lost_ms + dt*1000 : 0);
            if (_support_lost_ms >= 100) { fail("lower_support_lost"); break; }
            if (in.tilt < _progress_tilt - 2) { _progress_tilt = in.tilt; _progress_ms = now; }
            if (now - _committed_ms > c.descent_timeout_ms || now - _progress_ms > c.progress_timeout_ms) {
                fail("lower_descent_timeout"); break;
            }
            // v17: lifted off the arms (rebound): hold them where they caught
            // the body until it comes back down onto them.
            _ride_min_tilt = std::min(_ride_min_tilt, in.tilt);
            const bool lifted = in.tilt > c.rebound_hold_min_tilt && in.tilt > _ride_min_tilt + c.rebound_hold_deg;
            if (in.rate >= -descent_rate && in.rate <= c.calm_rate && !lifted) {
                _left = approach(_left, 0, in.arm_left, return_speed*dt, lead);
                _right = approach(_right, 0, in.arm_right, return_speed*dt, lead);
            }
            break;
        }
        case LowerPhase::GroundHold:
            _wheel_command = toward(_wheel_command, 0, c.wheel_stop_accel*dt);
            if (now - _committed_ms > c.descent_timeout_ms) { fail("lower_descent_timeout"); break; }
            if (!flat) { enter(LowerPhase::Descending, now); _progress_ms = now; _progress_tilt = in.tilt; _ride_min_tilt = in.tilt; break; }
            if (confirmed(flat, dt, c.flat_ms)) enter(LowerPhase::Retracting, now);
            break;
        case LowerPhase::Retracting:
            _wheel_command = 0;
            if (std::fabs(in.tilt - flat_ref) > c.flat_angle + 4 || std::fabs(in.rate) > 20) {
                fail("lower_ground_unstable"); break;
            }
            _left = approach(_left, 0, in.arm_left, c.retract_speed*dt, c.max_target_lead);
            _right = approach(_right, 0, in.arm_right, c.retract_speed*dt, c.max_target_lead);
            if (at(_left, 0) && at(_right, 0) && std::fabs(in.arm_left) < .06f
                && std::fabs(in.arm_right) < .06f && flat) finish("lower_complete");
            else if (elapsed > c.retract_timeout_ms) fail("lower_retract_timeout");
            break;
        default: break;
        }
    }

private:
    volatile LowerPhase _phase = LowerPhase::Idle;
    bool _probing = false, _fast = false;
    float _return_blend = 0;
    bool _committed = false, _supported = false, _left_touched = false, _right_touched = false, _catch_started = false;
    bool _canceled = false;
    float _left = 0, _right = 0, _sign_left = 0, _sign_right = 0, _wheel_command = 0;
    float _rest_left = 0, _rest_right = 0;
    float _wheel_opposite_ms = 0, _wheel_over_ms = 0, _operator_stale_ms = 0, _prepare_rate_ms = 0, _rebound_ms = 0;
    float _prepare_back_ms = 0;
    float _confirm_ms = 0, _progress_tilt = 0, _support_lost_ms = 0;
    float _prepare_tilt = 0, _launch_tilt = 0, _peak_fall_rate = 0, _ride_min_tilt = 0;
    float _touch_left = 0, _touch_right = 0, _impact_min_tilt = 0;
    uint32_t _phase_ms = 0, _progress_ms = 0, _committed_ms = 0, _catch_start_ms = 0, _impact_ms = 0;
    uint32_t _left_support_ms = 0, _right_support_ms = 0, _both_contact_ms = 0;
    const char* _reason = "lower_requested";
    static bool at(float a, float b) { return std::fabs(a-b) < .001f; }
    static bool valid(const LowerInput& i) {
        const float values[] = {i.tilt,i.rate,i.error,i.wheel_left,i.wheel_right,
            i.arm_left,i.arm_right,i.velocity_left,i.velocity_right,i.torque_left,i.torque_right};
        for (float v : values) if (!std::isfinite(v)) return false;
        return true;
    }
    static float toward(float value, float goal, float step) {
        return value + std::max(-step, std::min(step, goal-value));
    }
    static float approach(float value, float goal, float measured, float step, float lead) {
        const float next = toward(value, goal, step);
        return std::max(measured-lead, std::min(measured+lead, next));
    }
    static bool loaded(float measured, float /*velocity*/, float torque, float sign, const LowerConfig& c) {
        return measured*sign < -1.5f && std::fabs(torque) >= c.contact_torque;
    }
    bool confirmed(bool condition, float dt, uint32_t duration) {
        _confirm_ms = condition ? _confirm_ms+dt*1000 : 0;
        return _confirm_ms+.01f >= duration;
    }
    void enter(LowerPhase phase, uint32_t now) { _phase=phase; _phase_ms=now; _confirm_ms=0; }
    void fail(const char* reason) { _reason=reason; _phase=LowerPhase::Fault; _wheel_command=0; }
    void finish(const char* reason) { _reason=reason; _phase=LowerPhase::Complete; _wheel_command=0; }
    // v16b: a cancel needs a backward disturbance and arms near where they rested.
    bool cancelable(const LowerInput& in, bool backward) const {
        const LowerConfig c;
        const float reach = std::max(std::fabs(in.arm_left - _rest_left), std::fabs(in.arm_right - _rest_right));
        return backward && reach < c.cancel_max_reach;
    }
    // Pre-commit only: Reaching returns the arms (Canceling); Stopping ends at once.
    void cancel(const char* reason, uint32_t now) {
        _reason=reason; _canceled=true; _wheel_command=0;
        if (_phase == LowerPhase::Reaching) enter(LowerPhase::Canceling, now);
        else _phase = LowerPhase::Complete;
    }
};
} // namespace balance_math
