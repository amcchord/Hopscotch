#pragma once
// Boot health check for automatic OTA rollback. A newly installed image boots
// in ESP-IDF's "pending verify" state (the pinned bootloader is built with
// CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE). Firmware marks it valid after a
// sustained healthy run; a crash or reset before then makes the bootloader
// return to the previous slot. If the image runs but is observed unhealthy for
// a long time (no control ticks, or neither Bluetooth nor Wi-Fi came up) it
// requests rollback itself — but only while fully disarmed, and never once it
// has been seen healthy. Both actions write the otadata flash sector, so the
// caller must hold the control-owned maintenance interlock.
// Pure logic; tested in tests/test_boot_health.cpp.
#include <cstdint>

namespace boot_health {

enum class Action : uint8_t { None, MarkValid, Rollback };
enum class State : uint8_t { NotPending, Pending, Valid, RollingBack, Failed };

constexpr uint32_t CHECK_PERIOD_MS = 1000;
constexpr uint32_t MIN_UPTIME_MS = 20000;          // never mark valid before this
constexpr uint32_t HEALTHY_STREAK = 10;            // consecutive healthy judged checks
constexpr uint32_t MIN_TICKS_PER_CHECK = 10;       // 50 Hz loop alive (tolerates short holds)
constexpr uint32_t ROLLBACK_MIN_UPTIME_MS = 120000;
constexpr uint32_t ROLLBACK_UNHEALTHY_CHECKS = 90; // accumulated unhealthy judged checks
constexpr uint32_t RETRY_BACKOFF_CHECKS = 30;      // after a failed otadata write

struct Inputs {
    uint32_t uptime_ms = 0;
    uint32_t control_ticks = 0;  // monotonic 50 Hz control tick counter
    bool comms_ok = false;       // Bluetooth link started or Wi-Fi connected
    bool disarmed = false;       // safe to write flash / reboot
    bool paused = false;         // maintenance, USB test or dump: control ticks pause by design
};

class Monitor {
public:
    explicit Monitor(bool pending) : _state(pending ? State::Pending : State::NotPending) {}
    // Call about once per CHECK_PERIOD_MS. Returns the action the caller should
    // attempt now; report the outcome with completed().
    Action update(const Inputs& in) {
        if (_state != State::Pending) return Action::None;
        if (in.paused) { _have_ticks = false; return Action::None; }   // neither healthy nor unhealthy
        if (!_have_ticks) {   // first check after boot or a pause: baseline only
            _have_ticks = true;
            _last_ticks = in.control_ticks;
            return Action::None;
        }
        const bool ticking = in.control_ticks - _last_ticks >= MIN_TICKS_PER_CHECK;
        _last_ticks = in.control_ticks;
        if (ticking && in.comms_ok) {
            if (++_streak >= HEALTHY_STREAK) _healthy_seen = true;
        } else {
            _streak = 0;
            ++_unhealthy;
        }
        if (_backoff) { --_backoff; return Action::None; }
        if (_healthy_seen) return (in.uptime_ms >= MIN_UPTIME_MS && in.disarmed) ? Action::MarkValid : Action::None;
        if (in.uptime_ms >= ROLLBACK_MIN_UPTIME_MS && _unhealthy >= ROLLBACK_UNHEALTHY_CHECKS && in.disarmed)
            return Action::Rollback;
        return Action::None;
    }
    void completed(Action a, bool ok) {
        if (ok) {
            if (a == Action::MarkValid) _state = State::Valid;
            if (a == Action::Rollback) _state = State::RollingBack;
            return;
        }
        if (a == Action::Rollback) { _state = State::Failed; return; }   // never loop on reboot attempts
        _backoff = RETRY_BACKOFF_CHECKS;   // e.g. interlock busy or flash write failed
    }
    State state() const { return _state; }
    uint32_t streak() const { return _streak; }
    uint32_t unhealthy() const { return _unhealthy; }
    bool healthySeen() const { return _healthy_seen; }
    static const char* name(State s) {
        switch (s) {
        case State::NotPending: return "valid";
        case State::Pending: return "pending_verify";
        case State::Valid: return "marked_valid";
        case State::RollingBack: return "rolling_back";
        case State::Failed: return "rollback_failed";
        }
        return "unknown";
    }

private:
    State _state;
    bool _have_ticks = false, _healthy_seen = false;
    uint32_t _last_ticks = 0, _streak = 0, _unhealthy = 0, _backoff = 0;
};

}  // namespace boot_health
