#pragma once
// Boot health check for automatic OTA rollback. A newly installed image boots
// in ESP-IDF's "pending verify" state (the pinned bootloader is built with
// CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE). Firmware marks it valid only after a
// sustained healthy run; a crash or reset before then makes the bootloader
// return to the previous slot. If the image runs but stays unhealthy (no
// control ticks, or neither Bluetooth nor Wi-Fi came up) it requests rollback
// itself — but only while fully disarmed. Both actions write the otadata flash
// sector, so the caller must hold the control-owned maintenance interlock.
// Pure logic; tested in tests/test_boot_health.cpp.
#include <cstdint>

namespace boot_health {

enum class Action : uint8_t { None, MarkValid, Rollback };
enum class State : uint8_t { NotPending, Pending, Valid, RollingBack };

constexpr uint32_t CHECK_PERIOD_MS = 1000;
constexpr uint32_t MIN_UPTIME_MS = 20000;      // never decide before this
constexpr uint32_t HEALTHY_STREAK = 15;        // consecutive healthy 1 s checks
constexpr uint32_t MIN_TICKS_PER_CHECK = 40;   // 50 Hz control loop, with margin
constexpr uint32_t ROLLBACK_DEADLINE_MS = 120000;

struct Inputs {
    uint32_t uptime_ms = 0;
    uint32_t control_ticks = 0;  // monotonic 50 Hz control tick counter
    bool comms_ok = false;       // Bluetooth link started or Wi-Fi connected
    bool disarmed = false;       // safe to write flash / reboot
};

class Monitor {
public:
    explicit Monitor(bool pending) : _state(pending ? State::Pending : State::NotPending) {}
    // Call about once per CHECK_PERIOD_MS. Returns the action the caller should
    // attempt now; report the outcome with completed().
    Action update(const Inputs& in) {
        if (_state != State::Pending) return Action::None;
        const bool ticking = _have_ticks && in.control_ticks - _last_ticks >= MIN_TICKS_PER_CHECK;
        _have_ticks = true;
        _last_ticks = in.control_ticks;
        _streak = (ticking && in.comms_ok) ? _streak + 1 : 0;
        if (in.uptime_ms >= MIN_UPTIME_MS && _streak >= HEALTHY_STREAK) return in.disarmed ? Action::MarkValid : Action::None;
        if (in.uptime_ms >= ROLLBACK_DEADLINE_MS && in.disarmed) return Action::Rollback;
        return Action::None;
    }
    void completed(Action a, bool ok) {
        if (!ok) return;
        if (a == Action::MarkValid) _state = State::Valid;
        if (a == Action::Rollback) _state = State::RollingBack;
    }
    State state() const { return _state; }
    uint32_t streak() const { return _streak; }
    static const char* name(State s) {
        switch (s) {
        case State::NotPending: return "valid";
        case State::Pending: return "pending_verify";
        case State::Valid: return "marked_valid";
        case State::RollingBack: return "rolling_back";
        }
        return "unknown";
    }

private:
    State _state;
    bool _have_ticks = false;
    uint32_t _last_ticks = 0, _streak = 0;
};

}  // namespace boot_health
