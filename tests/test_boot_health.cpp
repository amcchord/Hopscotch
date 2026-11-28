// Boot health decisions for automatic OTA rollback (src/boot_health.h).
#include <cstdio>
#include <cstdlib>
#include "boot_health.h"

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

using namespace boot_health;

// Simulates one check per second; returns the first non-None action and its time.
static Action run(Monitor& m, uint32_t seconds, bool comms, bool disarmed, uint32_t ticks_per_s, uint32_t* at = nullptr,
                  uint32_t start_s = 0) {
    for (uint32_t s = start_s; s < start_s + seconds; ++s) {
        Inputs in{(s + 1) * 1000, (s + 1) * ticks_per_s, comms, disarmed};
        const Action a = m.update(in);
        if (a != Action::None) { if (at) *at = s + 1; return a; }
    }
    return Action::None;
}

int main() {
    Monitor done(false);   // USB-flashed or already verified images: never act
    CHECK(run(done, 300, false, true, 0) == Action::None && done.state() == State::NotPending);

    Monitor healthy(true);
    uint32_t at = 0;
    CHECK(run(healthy, 60, true, true, 50, &at) == Action::MarkValid);
    CHECK(at == 20);   // MIN_UPTIME_MS with a 15 s streak already established
    healthy.completed(Action::MarkValid, true);
    CHECK(healthy.state() == State::Valid && run(healthy, 300, false, true, 0) == Action::None);

    Monitor failed_write(true);   // a failed otadata write is retried next check
    CHECK(run(failed_write, 30, true, true, 50) == Action::MarkValid);
    failed_write.completed(Action::MarkValid, false);
    CHECK(failed_write.state() == State::Pending);

    Monitor no_comms(true);
    CHECK(run(no_comms, 300, false, true, 50, &at) == Action::Rollback && at == 120);
    Monitor stalled(true);        // control loop not ticking
    CHECK(run(stalled, 300, true, true, 10, &at) == Action::Rollback && at == 120);

    Monitor armed(true);          // never write flash or reboot while armed
    CHECK(run(armed, 300, false, false, 50) == Action::None);
    CHECK(run(armed, 5, false, true, 50, &at, 300) == Action::Rollback);

    Monitor armed_healthy(true);  // healthy but armed: wait, then mark valid (never roll back)
    CHECK(run(armed_healthy, 200, true, false, 50) == Action::None);
    CHECK(run(armed_healthy, 2, true, true, 50, nullptr, 200) == Action::MarkValid);

    Monitor flaky(true);          // streak restarts after an unhealthy second
    for (uint32_t s = 0; s < 30; ++s) {
        Inputs in{(s + 1) * 1000, (s + 1) * 50, s != 25, true};
        const Action a = flaky.update(in);
        CHECK(a == Action::None || s >= 19);
        if (s == 25) CHECK(flaky.streak() == 0);
    }
    CHECK(Monitor::name(State::Pending)[0] == 'p');
    printf("boot health tests passed\n");
    return 0;
}
