#pragma once
// Converts the control task's bounded NetworkSnapshot into the 240-byte link
// Status message. Pure function; runs on the link task (core 0).
#include <cstring>
#include "hoplink.h"
#include "network_snapshot.h"

namespace link_status {

inline uint16_t clamp16(uint32_t v) { return v > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(v); }

inline void fromSnapshot(const NetworkSnapshot& s, bool wifi_connected, uint32_t free_heap, hoplink::Status& out) {
    using namespace hoplink;
    memset(&out, 0, sizeof(out));
    out.uptime_ms = s.uptime_ms;
    out.snapshot_seq = s.sequence;
    uint16_t f = 0;
    if (s.drive_armed) f |= ST_DRIVE_ARMED;
    if (s.arm_armed) f |= ST_ARM_ARMED;
    if (s.arming) f |= ST_ARMING;
    if (s.link_up) f |= ST_RC_LINK_UP;
    if (s.balance_active) f |= ST_BALANCE_ACTIVE;
    if (s.saving_log) f |= ST_SAVING_LOG;
    if (s.rearm_required) f |= ST_REARM_REQUIRED;
    if (s.maintenance) f |= ST_MAINTENANCE;
    if (s.safe) f |= ST_MAINTENANCE_ALLOWED;
    if (s.calibration) f |= ST_CALIBRATION;
    if (s.test) f |= ST_TEST_MODE;
    if (s.simulation) f |= ST_SIMULATION;
    if (s.radio_link_up) f |= ST_RADIO_LINK_UP;
    if (wifi_connected) f |= ST_WIFI_CONNECTED;
    if (s.log_available) f |= ST_LOG_AVAILABLE;
    out.flags = f;
    out.rc_source = s.rc_source;
    out.balance_state = s.balance_state_id;
    out.rssi = s.rssi;
    out.lq = s.lq;
    out.rc_age_ms = clamp16(s.rc_age_ms);
    out.tilt = s.tilt; out.rate = s.rate; out.setpoint = s.setpoint;
    out.voltage = s.voltage_fresh ? s.voltage : 0.0f;
    out.current = s.current_fresh ? s.current : 0.0f;
    out.inner_fault = s.inner_fault;
    out.log_samples = s.log_samples;
    out.balance_max_us = s.balance_timing.max_us;
    out.control_max_us = s.control_timing.max_us;
    out.free_heap = free_heap;
    for (int i = 0; i < 6; ++i) {
        const NetworkMotor& m = s.motors[i];
        MotorStatus& o = out.motors[i];
        o.id = m.id;
        o.flags = static_cast<uint8_t>((m.online ? 1 : 0) | (m.enabled ? 2 : 0));
        o.error = m.error;
        o.age_ms = clamp16(m.age_ms);
        o.temp_c10 = static_cast<int16_t>(m.temp * 10.0f);
        o.pos = m.pos; o.vel = m.vel; o.torque = m.torque;
    }
    memcpy(out.channels, s.channels, sizeof(out.channels));
    copyText(out.state_name, sizeof(out.state_name), s.balance_state);
    copyText(out.end_reason, sizeof(out.end_reason), s.end_reason);
    out.boot_health = s.boot_health;
    out.posture = s.posture;
}

}  // namespace link_status
