#include "balance_floor_home.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
using namespace balance_math;

// Arms follow their targets until the floor; past it they compress a little
// and torque rises (2026-11-28 mapping: ~0.15 rad press gave ~1 Nm).
struct Rig {
    ArmFloorHome home;
    FloorHomeInput in;
    float floor[2] = {3.94f, 3.55f};   // absolute floor contacts (left, right)
    float down[2] = {-1.f, 1.f};       // center_left > 0, center_right < 0
    bool floor_present = true;
    bool stuck[2] = {false, false};
    uint32_t now = UINT32_MAX - 500;   // run through millis() rollover
    Rig(float left, float right) {
        in.tilt = -4; in.rate = 0; in.healthy = true;
        in.arm_left = left; in.arm_right = right;
        in.torque_left = -.13f; in.torque_right = -.07f;   // measured rest values
    }
    bool start() { return home.start(now, in, 1.768f, -1.767f); }
    void tick() {
        now += 20;
        home.step(now, .02f, in);
        const float target[2] = {home.left(), home.right()};
        float* arm[2] = {&in.arm_left, &in.arm_right};
        float* torque[2] = {&in.torque_left, &in.torque_right};
        for (int i = 0; i < 2; ++i) {
            if (stuck[i]) continue;
            const float p = floor_present ? std::max(0.f, (target[i] - floor[i])*down[i]) : 0.f;
            *arm[i] = p > 0 ? floor[i] + down[i]*p*.5f : target[i];
            *torque[i] = down[i]*(.1f + 8.f*p);
        }
    }
    int run(int limit = 400) {
        int n = 0;
        while (home.active() && n < limit) { tick(); ++n; }
        return n;
    }
};

int main() {
    { // The 2026-11-28 case: both arms 0.2 rad above the floor after a fall.
      Rig r(4.139f, 3.340f); assert(r.start() && r.home.active());
      const int ticks = r.run();
      assert(r.home.done() && !r.home.failed() && ticks < 60);
      // Forward = resting on the floor (the unpowered rest the tip deltas
      // were tuned from), not a fixed offset above the detected push.
      assert(std::fabs(r.home.forwardLeft() - r.floor[0]) < .02f);
      assert(std::fabs(r.home.forwardRight() - r.floor[1]) < .02f);
      assert(r.home.left() == r.home.forwardLeft() && r.home.right() == r.home.forwardRight());
    }
    { // Independent arms: one already on the floor, the other far up.
      Rig r(3.94f, 3.55f - 1.6f); assert(r.start());
      r.run(); assert(r.home.done());
      assert(std::fabs(r.home.forwardLeft() - 3.94f) < .02f);
      assert(std::fabs(r.home.forwardRight() - 3.55f) < .02f);
    }
    { // Target lead is bounded: an arm that cannot move is not wound up.
      Rig r(4.14f, 3.34f); r.stuck[0] = true; assert(r.start());
      for (int i = 0; i < 100; ++i) {
          r.tick();
          assert(std::fabs(r.home.left() - r.in.arm_left) <= .1201f);
      }
      r.run(); assert(r.home.failed());
      assert(std::strcmp(r.home.reason(), "Floor home timeout") == 0);
    }
    { // No floor (lifted robot): bounded travel, then refuse.
      Rig r(3.94f, 3.55f); r.floor_present = false; assert(r.start());
      const int ticks = r.run();
      assert(r.home.failed() && ticks <= 4.4f/.02f + 10);
      assert(std::strcmp(r.home.reason(), "Floor home: floor not found") == 0);
      assert(std::fabs(r.in.arm_left - (3.94f - 2.2f)) < .02f);
    }
    { // One noisy torque sample is not contact.
      Rig r(4.5f, 3.0f); assert(r.start());
      r.tick(); r.in.torque_left = -.9f; r.home.step(r.now += 20, .02f, r.in);
      r.in.torque_left = .1f; r.tick();
      assert(r.home.active());
      r.run(); assert(r.home.done() && std::fabs(r.home.forwardLeft() - 3.94f) < .06f);
    }
    { // Body must be lying still; nose rise or motion stops it.
      Rig r(4.1f, 3.4f); r.in.tilt = 30; assert(!r.start() && r.home.failed());
      Rig s(4.1f, 3.4f); s.in.rate = 25; assert(!s.start());
      // Stale feedback right after the blocking Speed-mode setup: hold still,
      // proceed once fresh (within 1 s), refuse if it never becomes fresh.
      Rig t(4.1f, 3.4f); t.in.healthy = false; assert(t.start());
      for (int i = 0; i < 10; ++i) { t.tick(); assert(t.home.active() && t.home.left() == 4.1f); }
      t.in.healthy = true; t.run(); assert(t.home.done());
      Rig t2(4.1f, 3.4f); t2.in.healthy = false; assert(t2.start());
      for (int i = 0; i < 50; ++i) t2.tick();
      assert(t2.home.active()); t2.tick();
      assert(t2.home.failed() && std::strcmp(t2.home.reason(), "Floor home stopped: stale feedback or disarmed") == 0);
      Rig u(4.5f, 3.0f); assert(u.start()); u.tick(); u.in.tilt = -4 + 2.1f; u.tick();
      assert(u.home.failed() && std::strcmp(u.home.reason(), "Floor home stopped: body moved") == 0);
      Rig v(4.5f, 3.0f); assert(v.start()); v.tick(); v.in.healthy = false; v.tick();
      assert(v.home.failed() && !v.home.active());
      Rig w(4.5f, 3.0f); assert(w.start()); w.in.torque_right = std::numeric_limits<float>::quiet_NaN();
      w.home.step(w.now += 20, .02f, w.in); assert(w.home.failed());
      Rig x(4.5f, 3.0f); assert(x.start()); x.home.step(x.now += 20, .2f, x.in); assert(x.home.failed());
    }
    { // Mirrored calibration sign works the other way round.
      Rig r(3.34f, 4.14f); r.down[0] = 1; r.down[1] = -1; r.floor[0] = 3.55f; r.floor[1] = 3.94f;
      r.in.torque_left = .1f; r.in.torque_right = -.1f;
      assert(r.home.start(r.now, r.in, -1.77f, 1.77f));
      r.run(); assert(r.home.done());
      assert(std::fabs(r.home.forwardLeft() - 3.55f) < .02f);
    }
    { // A floor that never unloads (stuck paddle): release stops 0.15 rad up.
      Rig r(4.14f, 3.34f); assert(r.start());
      int n = 0;
      while (r.home.active() && n++ < 400) {
          r.tick();
          r.in.torque_left = -.8f;   // left always reads as pushing once it has touched
      }
      assert(r.home.done());
      // Contact registers at the start (4.14); release is capped 0.15 above it.
      assert(r.home.forwardLeft() > 4.14f + .12f && r.home.forwardLeft() < 4.14f + .18f);
    }
    std::cout << "Floor home checks passed: post-fall offset, independent arms, bounded lead, no floor, noise, still-body guards, mirrored sign\n";
}
