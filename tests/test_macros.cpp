// GX12 macro channel decoding and macro sequences (src/macros.h).
#include "macros.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
using namespace macros;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++failures; } } while (0)

// EdgeTX mixer model for CH3 (scripts/radio_model_controls.py): integer
// weights and offsets in percent of 1024, channel clipped to +/-100 %,
// CRSF = 992 + out*0.8.
static uint16_t radio(uint8_t pressed_mask, int error_counts = 0) {
    long out = 0;
    for (int k = 1; k <= 6; ++k) {
        const int w = 1 << k;                      // 2,4,...,64 %
        const int offset = k == 1 ? w - 90 : w;    // SW1 carries the -90 % idle level
        const long src = (pressed_mask >> (k - 1)) & 1 ? 1024 : -1024;
        out += src * w / 100 + offset * 1024 / 100;
    }
    if (out > 1024) out = 1024;
    if (out < -1024) out = -1024;
    long crsf = std::lround(992 + out * 0.8) + error_counts;
    // ELRS full-resolution sticks drop the LSB of the 11-bit value.
    crsf &= ~1L;
    if (crsf < 172) crsf = 172;
    if (crsf > 1811) crsf = 1811;
    return static_cast<uint16_t>(crsf);
}

static void decoding() {
    CHECK(decode(radio(0)).level == Level::Idle);
    for (int k = 1; k <= 6; ++k) {
        for (int e = -3; e <= 3; ++e) {
            const Decoded d = decode(radio(static_cast<uint8_t>(1 << (k - 1)), e));
            CHECK(d.level == Level::Button && d.button == k);
        }
        CHECK(decode(encodeButton(static_cast<uint8_t>(k))).button == k);
    }
    // Every multi-button combination decodes as Multiple or Invalid, never a button.
    for (int m = 1; m < 64; ++m) {
        if (!(m & (m - 1))) continue;
        const Decoded d = decode(radio(static_cast<uint8_t>(m)));
        CHECK(d.level == Level::Multiple || d.level == Level::Invalid);
    }
    // Far between levels, out of range, and the throttle stick's endpoints.
    CHECK(decode(encodeMask(0) + 17).level == Level::Invalid);
    CHECK(decode(171).level == Level::Invalid);
    CHECK(decode(1812).level == Level::Invalid);
    CHECK(decode(172).level == Level::Invalid);   // stick at the bottom = old model
    CHECK(decode(1811).level == Level::Invalid);  // clipped combination
    CHECK(decode(992).level == Level::Invalid);   // centered stick / link default
}

static void buttons() {
    { // One press from a stable idle: accepted exactly once, after two ticks.
        Buttons b; uint32_t t = 1000; int got = 0;
        for (int i = 0; i < 30; ++i, t += 20) CHECK(b.update(t, radio(0), true) == 0);
        CHECK(b.present(t));
        CHECK(b.update(t, radio(4), true) == 0); t += 20;            // button 3
        const uint8_t p = b.update(t, radio(4), true); t += 20;
        CHECK(p == 3);
        for (int i = 0; i < 50; ++i, t += 20) got += b.update(t, radio(4), true);   // held
        CHECK(got == 0);
        // Released: needs 500 ms of idle before the next press counts.
        for (int i = 0; i < 10; ++i, t += 20) b.update(t, radio(0), true);
        b.update(t, radio(1), true); t += 20;
        CHECK(b.update(t, radio(1), true) == 0); t += 20;            // too soon after release
        for (int i = 0; i < 30; ++i, t += 20) b.update(t, radio(0), true);
        b.update(t, radio(1), true); t += 20;
        CHECK(b.update(t, radio(1), true) == 1);
    }
    { // A one-tick blip is not a press.
        Buttons b; uint32_t t = 0; int got = 0;
        for (int i = 0; i < 30; ++i, t += 20) b.update(t, radio(0), true);
        got += b.update(t, radio(8), true); t += 20;
        for (int i = 0; i < 30; ++i, t += 20) got += b.update(t, radio(0), true);
        CHECK(got == 0);
    }
    { // Old radio model: CH3 is the throttle stick. Sweeps never trigger.
        Buttons b; uint32_t t = 0; int got = 0;
        for (int pass = 0; pass < 4; ++pass) {
            const int step = pass + 1;   // slow to fast sweeps, both directions
            for (int v = 172; v <= 1811; v += step, t += 20) got += b.update(t, static_cast<uint16_t>(v), true);
            for (int v = 1811; v >= 172; v -= step, t += 20) got += b.update(t, static_cast<uint16_t>(v), true);
        }
        // Resting exactly on the idle level then sliding through button 1.
        for (int i = 0; i < 40; ++i, t += 20) got += b.update(t, encodeMask(0), true);
        for (int v = encodeMask(0); v <= encodeMask(1) + 4; ++v, t += 20) got += b.update(t, static_cast<uint16_t>(v), true);
        CHECK(got == 0);
    }
    { // Two buttons at once, then a lost frame: nothing; idle again re-enables.
        Buttons b; uint32_t t = 0; int got = 0;
        for (int i = 0; i < 30; ++i, t += 20) b.update(t, radio(0), true);
        for (int i = 0; i < 5; ++i, t += 20) got += b.update(t, radio(3), true);
        for (int i = 0; i < 30; ++i, t += 20) b.update(t, radio(0), true);
        got += b.update(t, radio(2), false); t += 20;                 // frame not valid
        got += b.update(t, radio(2), true); t += 20;
        got += b.update(t, radio(2), true); t += 20;
        CHECK(got == 0);
        b.reset();
        for (int i = 0; i < 30; ++i, t += 20) b.update(t, radio(0), true);
        b.update(t, radio(32), true); t += 20;
        CHECK(b.update(t, radio(32), true) == 6);
    }
    { // Without an idle level the channel is reported absent.
        Buttons b;
        for (uint32_t t = 0; t < 5000; t += 20) b.update(t, 992, true);
        CHECK(!b.present(5000));
    }
    CHECK(fromButton(2) == Id::Flip && fromButton(7) == Id::None);
    CHECK(contexts(Id::Jump) == CTX_FLAT && (contexts(Id::Twirl) & CTX_BALANCING) && (contexts(Id::Flip) & CTX_ON_BACK));
}

// Arms follow targets at their speed limit; torque reflects floor contact.
struct ArmSim {
    Input in;
    float base_l = 4.0f, base_r = 3.5f;
    float floor_press = -99.0f;  // paddle-up value below which the arms meet resistance
    ArmSim() { in.now_ms = 5000; in.arm_left = base_l; in.arm_right = base_r; }
    void follow(const Output& o) {
        if (!o.arms) return;
        auto move = [&](float& p, float target) {
            const float step = o.arm_speed * in.dt;
            p = std::fabs(target - p) <= step ? target : p + std::copysign(step, target - p);
        };
        move(in.arm_left, o.arm_left);
        move(in.arm_right, o.arm_right);
        const float up = in.arm_left - base_l;
        in.torque_left = up < floor_press ? 6.0f : 0.3f;
    }
};

static int run(Runner& r, ArmSim& s, int limit, float* min_l = nullptr, float* max_r = nullptr, int* ground = nullptr) {
    int n = 0;
    while (r.active() && n < limit) {
        s.in.now_ms += 20;
        const Output o = r.step(s.in);
        if (min_l && o.arms) *min_l = std::fmin(*min_l, o.arm_left);
        if (max_r && o.arms) *max_r = std::fmax(*max_r, o.arm_right);
        if (ground && o.ground && o.ground_steering != 0) ++*ground;
        s.follow(o);
        ++n;
    }
    return n;
}

static void sequences() {
    { // Jump: a fast mirrored kick into the floor, then home again.
        ArmSim s; Runner r;
        CHECK(r.start(Id::Jump, CTX_FLAT, s.in, s.base_l, s.base_r));
        float min_l = 99, max_r = -99;
        const int n = run(r, s, 1000, &min_l, &max_r);
        CHECK(r.finished() && r.result() == Result::Done);
        CHECK(std::fabs(min_l - (s.base_l + JUMP_KICK_RAD)) < 1e-4f);    // left -0.9
        CHECK(std::fabs(max_r - (s.base_r - JUMP_KICK_RAD)) < 1e-4f);    // right +0.9 (mirrored)
        CHECK(std::fabs(s.in.arm_left - s.base_l) < 0.16f && n < 150);
    }
    { // Operator stick aborts and the arms come home.
        ArmSim s; Runner r;
        r.start(Id::PushUps, CTX_FLAT, s.in, s.base_l, s.base_r);
        for (int i = 0; i < 120; ++i) { s.in.now_ms += 20; s.follow(r.step(s.in)); }
        s.in.throttle = 0.5f;
        run(r, s, 500);
        CHECK(r.result() == Result::AbortOperator);
        CHECK(std::fabs(s.in.arm_left - s.base_l) < 0.16f && std::fabs(s.in.arm_right - s.base_r) < 0.16f);
    }
    { // Body tilting past the envelope aborts (with recovery).
        ArmSim s; Runner r;
        r.start(Id::Wave, CTX_FLAT, s.in, s.base_l, s.base_r);
        for (int i = 0; i < 20; ++i) { s.in.now_ms += 20; s.follow(r.step(s.in)); }
        s.in.tilt = 30;
        run(r, s, 500);
        CHECK(r.result() == Result::AbortTilt);
    }
    { // Stalled arms abort.
        ArmSim s; Runner r; s.floor_press = -0.3f;
        r.start(Id::PushUps, CTX_FLAT, s.in, s.base_l, s.base_r);
        run(r, s, 2000);
        CHECK(r.result() == Result::AbortStall);
    }
    { // Unhealthy: stop immediately, no outputs, no recovery motion.
        ArmSim s; Runner r;
        r.start(Id::Jump, CTX_FLAT, s.in, s.base_l, s.base_r);
        s.in.healthy = false; s.in.now_ms += 20;
        const Output o = r.step(s.in);
        CHECK(!o.arms && !o.ground && r.finished() && r.result() == Result::AbortUnhealthy);
    }
    { // Twirl on the ground ends after ~one turn of yaw, injecting steering.
        ArmSim s; Runner r; s.in.yaw_rate = 120.0f; int ground = 0;
        r.start(Id::Twirl, CTX_FLAT, s.in, s.base_l, s.base_r);
        const int n = run(r, s, 1000, nullptr, nullptr, &ground);
        CHECK(r.result() == Result::Done && ground > 130 && ground < 150 && n < 190);
    }
    { // Twirl standing: pilot turn input; aborts if the balance ends.
        ArmSim s; Runner r; s.in.balancing = true;
        CHECK(r.start(Id::Twirl, CTX_BALANCING, s.in, s.base_l, s.base_r));
        s.in.now_ms += 20;
        const Output o = r.step(s.in);
        CHECK(o.pilot && o.pilot_turn > 0.2f && !o.arms && !o.ground);
        s.in.balancing = false; s.in.now_ms += 20;
        r.step(s.in);
        CHECK(r.finished() && r.result() == Result::AbortFell);
        CHECK(!r.start(Id::Jump, CTX_BALANCING, s.in, 0, 0));       // flat-only program
    }
    { // Every program is bounded even if the arms never reach their targets.
        for (int id = 1; id <= 6; ++id) {
            if (id == static_cast<int>(Id::Flip)) continue;
            for (uint8_t ctx : {static_cast<uint8_t>(CTX_FLAT), static_cast<uint8_t>(CTX_BALANCING)}) {
                ArmSim s; Runner r; s.in.balancing = true;
                if (!r.start(static_cast<Id>(id), ctx, s.in, s.base_l, s.base_r)) continue;
                int n = 0;
                while (r.active() && n < 2000) { s.in.now_ms += 20; r.step(s.in); ++n; }   // arms frozen
                CHECK(r.finished() && n * 20 <= static_cast<int>(MACRO_TIMEOUT_MS + RECOVER_MS + 40));
            }
        }
    }
}

int main() {
    decoding();
    buttons();
    sequences();
    if (failures) { std::printf("%d failure(s)\n", failures); return 1; }
    std::printf("test_macros: all passed\n");
    return 0;
}
