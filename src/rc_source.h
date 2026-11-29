#pragma once
// RC source arbitration: the GX12 radio (CRSF) or the Bluetooth link's
// "virtual transmitter". Both carry the same 16 CRSF channels, so all existing
// arming, rearm, trigger and failsafe logic in the control task is reused.
// Pure logic (no Arduino/FreeRTOS); unit-tested in tests/test_rc_source.cpp.
// Rules are specified in docs/LINK_PROTOCOL.md ("Control over the link").
#include <atomic>
#include <cstdint>
#include <cstring>
#include "hoplink.h"

namespace rc_source {

using hoplink::RcReason;
using hoplink::RcSource;

// Single-writer (link task) / single-reader (control task) mailbox for the
// latest virtual RC frame plus take/release requests. A seqlock keeps the
// 16-channel copy coherent across cores without blocking either side.
class VirtualRcMailbox {
public:
    // Link task.
    void write(const uint16_t channels[16], uint32_t now_ms) {
        const uint32_t s = _seq.load(std::memory_order_relaxed);
        _seq.store(s + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        memcpy(_channels, channels, sizeof(_channels));
        _rx_ms = now_ms;
        std::atomic_thread_fence(std::memory_order_release);
        _seq.store(s + 2, std::memory_order_release);
        _valid.store(true, std::memory_order_release);
        _frames.fetch_add(1, std::memory_order_relaxed);
    }
    void reject() { _rejected.fetch_add(1, std::memory_order_relaxed); }
    void requestTake() { _take.store(true); }
    void requestRelease() { _release.store(true); }
    // Every call starts a new session epoch: link control granted in an
    // earlier epoch is revoked, so a new host (or a re-Hello) can never
    // inherit control without passing the grant checks again.
    void setSession(bool connected, bool authenticated) {
        const bool authed = connected && authenticated;
        if (!authed) _valid.store(false);   // frames from a previous session never count
        _connected.store(connected); _authenticated.store(authed);
        _epoch.fetch_add(1);
    }
    uint32_t sessionEpoch() const { return _epoch.load(); }

    enum class Read : uint8_t { NoFrame, Ok, Busy };
    // Control task. Busy means the writer was mid-update (for example
    // preempted on core 0): keep using the previous frame, whose age keeps
    // growing, rather than treating contention as link loss.
    Read read(uint16_t channels[16], uint32_t& rx_ms) const {
        if (!_valid.load(std::memory_order_acquire)) return Read::NoFrame;
        for (int attempt = 0; attempt < 3; ++attempt) {
            const uint32_t before = _seq.load(std::memory_order_acquire);
            if (before & 1u) continue;
            uint16_t copy[16];
            memcpy(copy, _channels, sizeof(copy));
            const uint32_t rx = _rx_ms;
            std::atomic_thread_fence(std::memory_order_acquire);
            if (_seq.load(std::memory_order_relaxed) != before) continue;
            memcpy(channels, copy, sizeof(copy));
            rx_ms = rx;
            return Read::Ok;
        }
        return Read::Busy;
    }
    bool takeRequested() { return _take.exchange(false); }
    bool releaseRequested() { return _release.exchange(false); }
    bool connected() const { return _connected.load(); }
    bool authenticated() const { return _authenticated.load(); }
    uint32_t frames() const { return _frames.load(std::memory_order_relaxed); }
    uint32_t rejected() const { return _rejected.load(std::memory_order_relaxed); }

    // Control task publishes arbitration state; link task reports it.
    void publishState(RcSource source, RcReason reason) {
        _state.store(static_cast<uint16_t>((static_cast<uint16_t>(source) << 8) | static_cast<uint8_t>(reason)));
        _state_version.fetch_add(1);
    }
    uint32_t stateVersion() const { return _state_version.load(); }
    RcSource source() const { return static_cast<RcSource>(_state.load() >> 8); }
    RcReason reason() const { return static_cast<RcReason>(_state.load() & 0xFF); }

private:
    uint16_t _channels[16] = {};
    uint32_t _rx_ms = 0;
    std::atomic<uint32_t> _seq{0}, _frames{0}, _rejected{0}, _state_version{0}, _epoch{0};
    std::atomic<uint16_t> _state{0};
    std::atomic<bool> _valid{false}, _take{false}, _release{false};
    std::atomic<bool> _connected{false}, _authenticated{false};
};

struct Inputs {
    uint32_t now_ms = 0;
    bool radio_link_up = false;
    bool radio_drive_sw = false, radio_arms_sw = false;   // radio CH10 / CH9 HIGH
    bool all_disarmed = false;   // no group armed or arming, no motor enabled
    bool idle = false;           // no balance, maintenance, calibration, test, simulation, log save
    bool link_connected = false, link_authenticated = false;
    uint32_t link_session = 0;    // VirtualRcMailbox::sessionEpoch()
    bool link_frame_valid = false;
    uint32_t link_frame_age_ms = UINT32_MAX;
    bool link_drive_sw = false, link_arms_sw = false;     // switches in the latest link frame
    bool take_request = false, release_request = false;
    bool disarm_request = false;  // any web/link/USB disarm serviced this tick
    // Balance is riding through a signal loss (stop, hold, lay down): a
    // staleness/disconnect revoke waits until it is idle. Explicit release,
    // disarm and radio override still revoke at once.
    bool defer_link_loss = false;
};

struct Outputs {
    RcSource source = RcSource::Radio;
    bool changed = false;        // source changed this tick
    bool force_disarm = false;   // revoke: run the full emergency-disarm path
    bool reset_edges = false;    // re-latch switch/trigger edge state
    bool report = false;         // reason updated (send RcState)
    RcReason reason = RcReason::None;
};

class Arbiter {
public:
    Outputs update(const Inputs& in) {
        Outputs out;
        out.source = _source;
        if (_source == RcSource::Link) {
            RcReason revoke = RcReason::None;
            if (in.release_request) revoke = RcReason::Released;
            else if (in.disarm_request) revoke = RcReason::RevokedDisarm;
            else if (!in.link_connected || !in.link_authenticated || in.link_session != _session)
                revoke = RcReason::RevokedDisconnect;   // disconnect, de-auth or a new session
            else if (!in.link_frame_valid || in.link_frame_age_ms > hoplink::RC_REVOKE_MS) revoke = RcReason::RevokedTimeout;
            else if (radioOverride(in)) revoke = RcReason::RevokedRadioOverride;
            if (revoke != RcReason::None && in.defer_link_loss
                && (revoke == RcReason::RevokedTimeout || revoke == RcReason::RevokedDisconnect)) {
                // An operator moving a radio arm switch still takes over at once.
                if (radioOverride(in)) revoke = RcReason::RevokedRadioOverride;
                else {
                    _pending = revoke;   // the link counts as down meanwhile (see revokePending)
                    return out;
                }
            }
            _pending = RcReason::None;
            if (revoke != RcReason::None) {
                _source = RcSource::Radio;
                _baseline_valid = false;
                out.source = _source;
                out.changed = out.force_disarm = out.reset_edges = out.report = true;
                out.reason = _reason = revoke;
                return out;
            }
            if (in.take_request) { out.report = true; out.reason = _reason = RcReason::Granted; }
            return out;
        }
        if (in.release_request) {   // release wins over a take queued in the same tick
            out.report = true; out.reason = _reason = RcReason::Released;  // nothing to revoke
            return out;
        }
        if (!in.take_request) return out;
        RcReason denied = RcReason::None;
        if (!in.link_connected || !in.link_authenticated) denied = RcReason::DeniedUnauthorized;
        else if (!in.all_disarmed) denied = RcReason::DeniedArmed;
        else if (!in.idle) denied = RcReason::DeniedBusy;
        else if (!in.link_frame_valid || in.link_frame_age_ms > hoplink::RC_FRAME_TIMEOUT_MS) denied = RcReason::DeniedNoFrame;
        else if (in.link_drive_sw || in.link_arms_sw) denied = RcReason::DeniedSwitchesHigh;
        else if (in.radio_link_up && (in.radio_drive_sw || in.radio_arms_sw)) denied = RcReason::DeniedRadioArmed;
        out.report = true;
        if (denied != RcReason::None) { out.reason = _reason = denied; return out; }
        _source = RcSource::Link;
        _session = in.link_session;
        _baseline_valid = in.radio_link_up;
        _baseline_drive = in.radio_drive_sw; _baseline_arms = in.radio_arms_sw;
        out.source = _source;
        out.changed = out.reset_edges = true;
        out.reason = _reason = RcReason::Granted;
        return out;
    }
    RcSource source() const { return _source; }
    RcReason reason() const { return _reason; }
    // A deferred revoke: the link must be treated as down (no pilot input from
    // a stale or new session) until the revoke runs.
    bool revokePending() const { return _pending != RcReason::None; }

private:
    // Any observed change of a radio arm switch while the radio is linked
    // returns control to the operator. Linking (or relinking) only records a
    // baseline; it never revokes by itself.
    bool radioOverride(const Inputs& in) {
        if (!in.radio_link_up) { _baseline_valid = false; return false; }
        if (!_baseline_valid) {
            _baseline_valid = true;
            _baseline_drive = in.radio_drive_sw; _baseline_arms = in.radio_arms_sw;
            return false;
        }
        return in.radio_drive_sw != _baseline_drive || in.radio_arms_sw != _baseline_arms;
    }
    RcSource _source = RcSource::Radio;
    RcReason _reason = RcReason::None, _pending = RcReason::None;
    uint32_t _session = 0;
    bool _baseline_valid = false, _baseline_drive = false, _baseline_arms = false;
};

// Age of a frame received at rx_ms, measured at now_ms. The link task may
// stamp a frame after the control task sampled its clock; never underflow.
inline uint32_t frameAge(uint32_t now_ms, uint32_t rx_ms) {
    return static_cast<int32_t>(now_ms - rx_ms) > 0 ? now_ms - rx_ms : 0;
}

inline float normalize(uint16_t raw) {
    const float v = (static_cast<float>(raw) - hoplink::CRSF_MID) / static_cast<float>(hoplink::CRSF_MAX - hoplink::CRSF_MID);
    return v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v);
}

}  // namespace rc_source
