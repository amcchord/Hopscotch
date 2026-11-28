// Boot health decisions for automatic OTA rollback (src/boot_health.h).
#include <cstdio>
#include <cstdlib>
#include <functional>
#include "boot_health.h"

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

using namespace boot_health;

struct Sim {
    Monitor m;
    uint32_t s = 0, ticks = 0;
    explicit Sim(bool pending) : m(pending) {}
    // Advances `seconds` one-second checks. `tick_rate(s)` = control ticks that
    // second; `inputs(s, in)` adjusts comms/disarmed/paused. Returns the first action.
    Action run(uint32_t seconds, std::function<uint32_t(uint32_t)> tick_rate,
               std::function<void(uint32_t, Inputs&)> inputs, uint32_t* at = nullptr) {
        for (uint32_t end = s + seconds; s < end;) {
            ticks += tick_rate(s);
            ++s;
            Inputs in{s * 1000, ticks, true, true, false};
            inputs(s, in);
            const Action a = m.update(in);
            if (a != Action::None) { if (at) *at = s; return a; }
        }
        return Action::None;
    }
};
static uint32_t normal(uint32_t) { return 50; }
static void healthy(uint32_t, Inputs&) {}

int main() {
    uint32_t at = 0;
    Sim done(false);   // USB-flashed or already verified images: never act
    CHECK(done.run(300, [](uint32_t) { return 0u; }, [](uint32_t, Inputs& in) { in.comms_ok = false; }) == Action::None);

    Sim ok(true);
    CHECK(ok.run(60, normal, healthy, &at) == Action::MarkValid && at == 20);
    ok.m.completed(Action::MarkValid, true);
    CHECK(ok.m.state() == State::Valid && ok.run(300, normal, healthy) == Action::None);

    // Review scenario A: armed until 130 s, then a 0.5 s log-copy hold before
    // the check. A healthy image must be marked valid, never rolled back.
    Sim armed(true);
    CHECK(armed.run(130, normal, [](uint32_t, Inputs& in) { in.disarmed = false; }) == Action::None);
    CHECK(armed.m.healthySeen());
    CHECK(armed.run(5, [](uint32_t s) { return s == 130 ? 25u : 50u; }, healthy, &at) == Action::MarkValid);

    // Review scenario B: Wi-Fi configured but absent holds maintenance 12 s of
    // every 30 s. Paused checks are neither healthy nor unhealthy.
    Sim wifi(true);
    auto holds = [](uint32_t s, Inputs& in) { in.paused = (s % 30) < 12; };
    CHECK(wifi.run(300, [](uint32_t s) { return (s % 30) < 12 ? 0u : 50u; }, holds, &at) == Action::MarkValid);
    CHECK(at > 20);

    // Genuinely unhealthy images: no comms, or a stalled control loop.
    Sim no_comms(true);
    CHECK(no_comms.run(300, normal, [](uint32_t, Inputs& in) { in.comms_ok = false; }, &at) == Action::Rollback && at == 120);
    Sim stalled(true);
    CHECK(stalled.run(300, [](uint32_t) { return 2u; }, healthy, &at) == Action::Rollback && at == 120);
    // Never while armed; rollback once disarmed.
    Sim armed_bad(true);
    CHECK(armed_bad.run(300, normal, [](uint32_t, Inputs& in) { in.comms_ok = false; in.disarmed = false; }) == Action::None);
    CHECK(armed_bad.run(3, normal, [](uint32_t, Inputs& in) { in.comms_ok = false; }) == Action::Rollback);
    // A failed rollback attempt is final (no reboot loop of interlock grants).
    armed_bad.m.completed(Action::Rollback, false);
    CHECK(armed_bad.m.state() == State::Failed && armed_bad.run(200, normal, healthy) == Action::None);
    // Mostly paused (USB test session) never accumulates "unhealthy" time.
    Sim testing(true);
    CHECK(testing.run(400, [](uint32_t) { return 0u; }, [](uint32_t, Inputs& in) { in.paused = true; }) == Action::None);
    CHECK(testing.m.unhealthy() == 0);
    // Once seen healthy, later trouble never rolls back.
    Sim later(true);
    CHECK(later.run(15, normal, [](uint32_t, Inputs& in) { in.disarmed = false; }) == Action::None && later.m.healthySeen());
    CHECK(later.run(300, normal, [](uint32_t, Inputs& in) { in.comms_ok = false; in.disarmed = false; }) == Action::None);
    CHECK(later.run(2, normal, [](uint32_t, Inputs& in) { in.comms_ok = false; }) == Action::MarkValid);
    // A failed mark-valid write backs off instead of grabbing the interlock every second.
    later.m.completed(Action::MarkValid, false);
    CHECK(later.run(RETRY_BACKOFF_CHECKS - 1, normal, healthy) == Action::None);
    CHECK(later.run(3, normal, healthy) == Action::MarkValid);
    CHECK(Monitor::name(State::Pending)[0] == 'p' && Monitor::name(State::Failed)[0] == 'r');
    printf("boot health tests passed\n");
    return 0;
}
