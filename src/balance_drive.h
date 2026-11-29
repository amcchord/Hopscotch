#pragma once
#include "balance_math.h"

namespace balance_math {
// Separate driving-rate filter. The original stationary/startup rate remains
// untouched. Call only on a fresh IMU sample, with that sample's actual dt.
class DriveRateFilter {
public:
    float update(float raw, float dt, float tau) {
        if (!std::isfinite(raw) || !std::isfinite(dt) || dt<=0 || dt>.02f
            || !std::isfinite(tau) || tau<0) {
            reset(); return 0;
        }
        if (!_initialized) { _value=raw; _initialized=true; }
        else _value+=dt/(tau+dt)*(raw-_value);
        return _value;
    }
    void reset() { _value=0; _initialized=false; }
private:
    float _value=0;
    bool _initialized=false;
};

struct DriveArmConfig {
    float ordinary_scale, ordinary_limit, headroom, error, rate, confirm_ms;
    float severe_error, severe_rate;
};
class DriveArmRecovery {
public:
    static float ordinary(float demand,const DriveArmConfig& c) {
        return clamp(demand*c.ordinary_scale,-c.ordinary_limit,c.ordinary_limit);
    }
    void reset() { _qualifying_ms=0; _direction=0; }
    bool update(bool driving,float command,float speed_error,float angle_error,
                float rate,float dt,float limit,float speed_threshold,
                const DriveArmConfig& c) {
        if (!driving || !std::isfinite(command) || !std::isfinite(speed_error)
            || !std::isfinite(angle_error) || !std::isfinite(rate)
            || !std::isfinite(dt) || dt<=0 || dt>.1f) { reset(); return false; }
        // Positive outward rate means the body is moving away from its target.
        const float outward=angle_error>0 ? -rate : rate;
        const bool moving_away=std::fabs(angle_error)>=c.error && outward>=c.rate;
        const bool velocity_disturbance=std::fabs(speed_error)>speed_threshold;
        const bool near_limit=limit-std::fabs(command)<=c.headroom;
        const bool qualifying=velocity_disturbance && moving_away && near_limit;
        const float direction=angle_error>0 ? 1.0f : -1.0f;
        if (!qualifying) reset();
        else {
            if (direction!=_direction) _qualifying_ms=0;
            _direction=direction;
            _qualifying_ms+=dt*1000;
        }
        // A large and worsening lean is urgent even before a wheel rails.
        const bool severe=velocity_disturbance && std::fabs(angle_error)>=c.severe_error
                          && outward>=c.severe_rate;
        return severe || _qualifying_ms+.001f>=c.confirm_ms;
    }
private:
    float _qualifying_ms=0, _direction=0;
};

struct DriveConfig {
    float angle_gain, rate_gain, speed_gain, speed_error_limit;
    float acceleration_limit, handoff_rate;
    // Speed-error integral while driving (0 disables). Sustaining a speed on
    // carpet needs a steady lean; P alone held it with a speed deficit
    // (2026-11-28: 32-64 % forward, 6-17 % backward of the request).
    // No default member initializers: the ESP32 toolchain is C++11, where
    // they make this a non-aggregate. Pass 0, 0 to disable.
    float speed_integral_gain, speed_integral_limit;
    // Integrate only within this speed error (rad/s): the non-minimum-phase
    // lean-up lag (~1 s) otherwise winds it up (+30 % overshoot at stick 0.3).
    float speed_integral_band;
};
struct DriveResult { float raw, speed, acceleration; bool active; };

// While driving, turn tilt/rate/speed error into wheel ACCELERATION, then
// integrate the motor velocity reference. This actuator state is not a second
// equilibrium estimator; the existing outer integral remains the learned bias.
class BalanceDrive {
public:
    void reset() { _speed=0; _speed_integral=0; _active=false; _handoff=false; }
    float speedIntegral() const { return _speed_integral; }
    DriveResult step(bool enabled, float angle_error, float body_rate,
                     float measured_speed, float target_speed, float pd_command,
                     float previous_command, float dt, float max_speed,
                     const DriveConfig& c) {
        if (!std::isfinite(dt) || dt <= 0 || dt > .02f
            || !std::isfinite(angle_error) || !std::isfinite(body_rate)
            || !std::isfinite(measured_speed) || !std::isfinite(target_speed)
            || !std::isfinite(pd_command) || !std::isfinite(previous_command)) {
            reset(); return {0,0,0,false};
        }
        if (enabled) {
            if (!_active) { _speed=clamp(previous_command,-max_speed,max_speed); _speed_integral=0; }
            _active=true; _handoff=false;
            if (c.speed_integral_gain > 0 && std::fabs(measured_speed-target_speed) < c.speed_integral_band)
                _speed_integral=clamp(_speed_integral+(measured_speed-target_speed)*dt,
                                      -c.speed_integral_limit,c.speed_integral_limit);
            // Bound the travel demand separately; balance still has the full
            // configured acceleration and common-speed authority to catch lean.
            float acceleration = c.angle_gain*angle_error-c.rate_gain*body_rate
                + c.speed_gain*clamp(measured_speed-target_speed,
                                     -c.speed_error_limit,c.speed_error_limit)
                + c.speed_integral_gain*_speed_integral;
            acceleration=clamp(acceleration,-c.acceleration_limit,c.acceleration_limit);
            const float raw=_speed+acceleration*dt;
            _speed=clamp(raw,-max_speed,max_speed); // actuator anti-windup
            return {raw,_speed,acceleration,true};
        }
        if (_active) { _active=false; _handoff=true; _speed_integral=0; }
        if (_handoff) {
            const float target=clamp(pd_command,-max_speed,max_speed);
            _speed+=clamp(target-_speed,-c.handoff_rate*dt,c.handoff_rate*dt);
            if (_speed==target) _handoff=false;
            return {_speed,_speed,0,_handoff};
        }
        _speed=clamp(pd_command,-max_speed,max_speed);
        return {pd_command,_speed,0,false};
    }
private:
    float _speed=0, _speed_integral=0;
    bool _active=false, _handoff=false;
};
}
