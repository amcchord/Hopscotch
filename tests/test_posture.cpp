// Posture state machine (src/posture.h) against a small simulated robot:
// arming, the balance controller's hop / laydown responses, falls, the arm
// lever off and onto its back, lowering on the arms, and macros.
#include "posture.h"
#include <cmath>
#include <cstdio>
#include <string>
using namespace posture;
using macros::Id;

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d %s  [state %s reason %s]\n", __FILE__, __LINE__, #c, \
    stateName(r.pc.state()), reasonName(r.pc.reason())); ++failures; } } while (0)

struct Robot {
    Controller pc;
    Input in;
    Output out;
    float fwd_l = 4.0f, fwd_r = 3.5f;
    // balance controller model
    uint8_t balance = 0;
    uint32_t phase_ms = 0;
    bool lower_pending = false;
    int hop_requests = 0, lay_requests = 0;
    enum class Hop { Ok, FallFlat, FallBack, Refuse } next_hop = Hop::Ok;
    bool lower_fault = false;          // laydown ends propped on the arms
    bool refuse_always = false;        // the balance controller refuses every start
    int lost_ticks = 0;                // RC loss: balance rides through, lays down after 3 s
    // arming model
    int arm_ticks = 0, drive_ticks = 0, drive_disarms = 0;
    // lever / lowering kinematics
    State last_state = State::Off;
    float lever_base = 0, lower_tilt0 = 0, lower_dist0 = 1;
    bool landed = false;
    float prev_tilt = 0;
    bool stalled_arms = false;
    int arms_owned_ticks = 0, releases = 0, max_attempts = 0;

    Robot() {
        in.now_ms = 1000000; in.rc_ok = true; in.motors_ok = in.imu_ok = true;
        in.volts_fresh = true; in.volts = 24.0f;
        in.fwd_left = fwd_l; in.fwd_right = fwd_r; in.fwd_valid = true;
        in.arm_left = fwd_l; in.arm_right = fwd_r; in.torque_left = in.torque_right = 0.3f;
        in.macro_channel = true;
    }
    static float wrap(float u) { return u > 180.0f ? u - 360.0f : u; }
    void setTilt(float t) { in.tilt = t; }

    void step() {
        in.now_ms += 20;
        in.balance = balance;
        out = pc.update(in);
        in.macro_press = 0;
        in.reset_edges = false;
        if (pc.standAttempts() > max_attempts) max_attempts = pc.standAttempts();
        if (out.arms_own) ++arms_owned_ticks;
        if (out.arms_release) ++releases;
        motors();
        balanceModel();
        arms();
        kinematics();
        const float t = in.tilt;
        float d = t - prev_tilt;
        if (d > 180) d -= 360;
        if (d < -180) d += 360;
        in.rate = d / 0.02f;
        prev_tilt = t;
    }
    void run(int ticks) { for (int i = 0; i < ticks; ++i) step(); }
    bool until(State s, int limit = 3000) {
        for (int i = 0; i < limit; ++i) { if (pc.state() == s) return true; step(); }
        return pc.state() == s;
    }
    void motors() {
        if (!in.master) { in.arms_armed = in.drive_armed = in.arming = false; arm_ticks = drive_ticks = 0; return; }
        if (out.drive_release) {
            if (in.drive_armed) ++drive_disarms;
            in.drive_armed = false; drive_ticks = 0;
        }
        in.arming = false;
        if (!in.drive_armed && !out.drive_release) { in.arming = true; if (++drive_ticks >= 10) in.drive_armed = true; }
        else if (!in.arms_armed) { in.arming = true; if (++arm_ticks >= 10) in.arms_armed = true; }
    }
    void balanceModel() {
        const uint32_t now = in.now_ms;
        if (balance && (!in.master || !out.balance_enable)) {   // hard abort / disengage
            if (balance == 2) in.tilt = 0;
            balance = 0; lower_pending = false;
        }
        lost_ticks = in.rc_ok ? 0 : lost_ticks + 1;
        if (balance == 2 && lost_ticks >= 150) { balance = 4; phase_ms = now; lower_pending = false; }
        switch (balance) {
        case 0:
            if (out.balance_request && in.arms_armed) {
                ++hop_requests;
                if (refuse_always || next_hop == Hop::Refuse || std::fabs(in.tilt) > 12.0f) { next_hop = Hop::Ok; break; }
                balance = 1; phase_ms = now;
            }
            break;
        case 1:
            in.tilt = std::fmin(84.0f, (now - phase_ms) / 1500.0f * 84.0f);
            if (now - phase_ms >= 1500) {
                if (next_hop == Hop::FallFlat) { balance = 0; in.tilt = 1.5f; next_hop = Hop::Ok; }
                else if (next_hop == Hop::FallBack) { balance = 0; in.tilt = -170.0f; next_hop = Hop::Ok; }
                else { balance = 2; phase_ms = now; }
            }
            break;
        case 2:
            in.tilt = 84.0f;
            if (out.balance_request) { ++lay_requests; if (!lower_pending) { lower_pending = true; phase_ms = now; } }
            if (lower_pending && now - phase_ms >= 300) { balance = 4; phase_ms = now; lower_pending = false; }
            break;
        case 4:
            in.tilt = std::fmax(0.0f, 84.0f - (now - phase_ms) / 1500.0f * 84.0f);
            if (lower_fault && in.tilt <= 40.0f) { balance = 0; in.tilt = 40.0f; lower_fault = false; break; }
            if (now - phase_ms >= 1500) { balance = 0; in.tilt = 0.5f; }
            break;
        }
    }
    void arms() {
        if (!out.arms_own || balance) return;
        auto move = [&](float& p, float target) {
            const float step = std::fmin(out.arm_speed, 6.0f) * 0.02f;
            p = std::fabs(target - p) <= step ? target : p + std::copysign(step, target - p);
        };
        if (!stalled_arms) { move(in.arm_left, out.arm_left); move(in.arm_right, out.arm_right); }
        in.torque_left = in.torque_right = stalled_arms ? 5.0f : 0.3f;
    }
    void kinematics() {
        const State s = pc.state();
        if (s != last_state) {
            if (s == State::SelfRighting || s == State::Flipping) { lever_base = in.arm_left; landed = false; }
            if (s == State::LoweringOnArms) {
                lower_tilt0 = in.tilt;
                lower_dist0 = std::fmax(1e-3f, std::fabs(in.arm_left - fwd_l) + std::fabs(in.arm_right - fwd_r));
            }
            last_state = s;
        }
        if (balance) return;
        if (s == State::SelfRighting && !landed) {
            const float n = in.arm_left - lever_base;           // left motor + while self-righting
            if (n >= 2.4f) { landed = true; in.tilt = 2.0f; }    // falls forward onto its wheels
            else in.tilt = wrap(180.0f - std::fmin(100.0f, n / 2.2f * 82.0f) + 10.0f);
        } else if (s == State::Flipping && !landed) {
            const float n = lever_base - in.arm_left;            // left motor - while going over
            if (n >= 2.0f) { landed = true; in.tilt = -172.0f; } // falls backward onto its back
            else in.tilt = std::fmin(78.0f, n / 1.78f * 78.0f);
        } else if (s == State::LoweringOnArms) {
            const float dist = std::fabs(in.arm_left - fwd_l) + std::fabs(in.arm_right - fwd_r);
            in.tilt = lower_tilt0 * dist / lower_dist0;
        }
    }
    void press(uint8_t button) { in.macro_press = button; step(); }
};

static void standAndLay() {
    Robot r;
    r.run(5);
    CHECK(r.pc.state() == State::Off && !r.out.balance_enable);
    r.in.master = true;
    r.run(2);
    CHECK(r.pc.state() == State::Arming);
    CHECK(r.until(State::Flat, 100));
    CHECK(r.out.balance_enable && !r.pc.busy());
    r.in.stand = true;
    CHECK(r.until(State::StandingUp, 200));
    CHECK(r.hop_requests == 1);
    CHECK(r.until(State::Balancing, 200));
    r.run(50);
    r.in.stand = false;
    r.step();
    CHECK(r.pc.state() == State::LayingDown && r.lay_requests == 1);
    CHECK(r.until(State::Flat, 300));
    CHECK(std::fabs(r.in.tilt) < 1.0f && r.hop_requests == 1);
    r.in.master = false;
    r.step();
    CHECK(r.pc.state() == State::Off);
}

static void armingWithSdUpNeedsCycle() {
    Robot r;
    r.in.stand = true; r.in.master = true;
    r.run(60);
    CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::CycleSd && r.hop_requests == 0);
    CHECK(std::string(r.pc.label()) == "CYCLE SD");
    r.in.stand = false; r.run(3);
    CHECK(r.pc.state() == State::Flat);
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 300) && r.hop_requests == 1);
    // Link/radio source change while SD is on: cycle again before the next stand.
    r.in.reset_edges = true; r.step();
    r.in.master = false; r.step();
    r.in.master = true;
    r.run(80);
    CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::CycleSd);
}

static void fallsRetryThenGiveUp() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.next_hop = Robot::Hop::FallFlat;
    r.in.stand = true;
    CHECK(r.until(State::Settling, 300));
    CHECK(r.pc.standAttempts() == 1);
    // Cool-down: no new request for at least COOLDOWN_MS.
    const int before = r.hop_requests;
    r.run(COOLDOWN_MS / 20 - 5);
    CHECK(r.hop_requests == before);
    r.next_hop = Robot::Hop::FallFlat;
    CHECK(r.until(State::StandingUp, 300) && r.pc.standAttempts() == 2);
    CHECK(r.until(State::Settling, 300));
    r.next_hop = Robot::Hop::FallFlat;
    CHECK(r.until(State::StandingUp, 300) && r.pc.standAttempts() == 3);
    CHECK(r.until(State::GaveUp, 600));
    CHECK(r.pc.reason() == Reason::AttemptsExhausted && r.hop_requests == 3);
    r.run(200);
    CHECK(r.pc.state() == State::GaveUp && r.hop_requests == 3);   // hands off while SD stays on
    r.in.stand = false; r.run(2);
    CHECK(r.pc.state() == State::Flat && r.pc.standAttempts() == 0);
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 300) && r.hop_requests == 4);
}

static void longBalanceResetsAttempts() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.next_hop = Robot::Hop::FallFlat;
    r.in.stand = true;
    r.until(State::Settling, 300);
    CHECK(r.until(State::Balancing, 400) && r.pc.standAttempts() == 2);
    r.run(SUCCESS_MS / 20 + 5);
    CHECK(r.pc.standAttempts() == 0);
    r.balance = 0; r.in.tilt = 0.5f;            // falls forward after a good run
    CHECK(r.until(State::Settling, 10));
    CHECK(r.until(State::Balancing, 400) && r.pc.standAttempts() == 1);
}

static void fallOntoBackSelfRightsThenStands() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.next_hop = Robot::Hop::FallBack;
    r.in.stand = true;
    CHECK(r.until(State::Settling, 300));
    CHECK(r.until(State::SelfRighting, 300));
    // Wheels are released first; the lever waits for the drive to disarm.
    CHECK(r.out.drive_release);
    r.step();
    CHECK(!r.in.drive_armed && r.drive_disarms == 1);
    float max_left = 0, min_right = 99;
    for (int i = 0; i < 4000 && r.pc.state() == State::SelfRighting; ++i) {
        r.step();
        if (r.out.arms_own) { max_left = std::fmax(max_left, r.out.arm_left - r.fwd_l); min_right = std::fmin(min_right, r.out.arm_right - r.fwd_r); }
        CHECK(r.out.drive_release || r.pc.state() != State::SelfRighting);
    }
    CHECK(max_left > 2.3f && min_right < -2.3f);          // mirrored lever: left +, right -
    CHECK(r.pc.state() == State::Settling && std::fabs(r.in.tilt) < 5);
    CHECK(r.releases >= 1);
    CHECK(r.until(State::Balancing, 600));                // drive re-armed, then the hop
    CHECK(r.hop_requests == 2);
}

static void proppedAfterLoweringFaultLowersOnArms() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.in.stand = true; r.until(State::Balancing, 300);
    r.in.arm_left = r.fwd_l + 1.2f; r.in.arm_right = r.fwd_r - 0.9f;   // support arms
    r.run(30);
    r.lower_fault = true;
    r.in.stand = false;
    CHECK(r.until(State::Settling, 300));
    CHECK(std::fabs(r.in.tilt - 40.0f) < 1);
    CHECK(r.until(State::LoweringOnArms, 300));
    CHECK(r.until(State::Settling, 1500));
    CHECK(std::fabs(r.in.arm_left - r.fwd_l) < 0.01f && std::fabs(r.in.tilt) < 2);
    CHECK(r.until(State::Flat, 300));
    CHECK(r.hop_requests == 1);                            // SD off: no new stand
}

static void manualProppingIsLeftAlone() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.in.tilt = 35.0f;                                     // operator nudged the nose up
    r.run(200);
    CHECK(r.pc.state() == State::Flat && r.arms_owned_ticks == 0);
    r.in.fwd_valid = false;
    r.in.stand = true;                                     // stand request while propped, unknown Forward
    r.run(5);
    CHECK(r.pc.state() == State::GaveUp && r.pc.reason() == Reason::NeedsHelp);
}

static void blockers() {
    { // Battery at the stop voltage: no stand, but a laydown still works.
        Robot r;
        r.in.master = true; r.until(State::Flat, 100);
        r.in.stand = true; r.until(State::Balancing, 300);
        r.in.volts = 21.8f;
        r.in.stand = false;
        CHECK(r.until(State::Flat, 400));
        r.in.stand = true; r.run(5);
        CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::BatteryLow && r.hop_requests == 1);
        r.press(1);
        CHECK(r.pc.lastResult() == macros::Result::Refused);
    }
    { // Sticks held: waits, then stands once they are centered.
        Robot r;
        r.in.master = true; r.until(State::Flat, 100);
        r.in.throttle = 0.4f; r.in.stand = true; r.run(20);
        CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::SticksNotCentered && !r.pc.busy());
        r.in.throttle = 0;
        CHECK(r.until(State::Balancing, 300));
    }
    { // Motor fault blocks; refused stand-ups count as attempts.
        Robot r;
        r.in.master = true; r.until(State::Flat, 100);
        r.in.motors_ok = false; r.in.stand = true; r.run(5);
        CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::MotorFault);
        r.in.motors_ok = true;
        r.refuse_always = true;
        CHECK(r.until(State::GaveUp, 1000) && r.hop_requests == 3 && r.pc.reason() == Reason::AttemptsExhausted);
    }
}

static void rcLossDropsSequences() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.in.tilt = -168.0f; r.run(60);
    CHECK(r.pc.state() == State::OnBack);
    r.in.stand = true;
    CHECK(r.until(State::SelfRighting, 200));
    r.run(100);
    CHECK(r.out.arms_own);
    r.in.rc_ok = false; r.step();
    CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::RcLost);
    CHECK(r.out.arms_release && !r.out.arms_own && r.out.balance_enable);   // failsafe aborts balance
    r.in.rc_ok = true; r.run(5);
    CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::CycleSd && !r.out.arms_own);
}

static void rcLossWhileStandingFollowsTheRideThrough() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 300) && r.hop_requests == 1);
    r.run(20);
    // Short stall: balance keeps standing; SD keeps working once the link returns.
    r.in.rc_ok = false; r.run(30);
    CHECK(r.balance == 2 && r.pc.state() == State::Balancing && r.pc.reason() == Reason::RcLost);
    CHECK(r.out.balance_enable && !r.out.balance_request && r.lay_requests == 0);
    r.in.rc_ok = true; r.run(5);
    CHECK(r.pc.state() == State::Balancing && r.pc.reason() == Reason::None);
    r.in.stand = false; r.step();
    CHECK(r.pc.state() == State::LayingDown && r.lay_requests == 1);
    CHECK(r.until(State::Flat, 300) && r.hop_requests == 1);
    // Long loss: the balance controller lays itself down; standing again needs SD cycled.
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 300) && r.hop_requests == 2);
    r.run(20);
    r.in.rc_ok = false;
    r.run(160);
    CHECK(r.balance == 4 && r.pc.state() == State::LayingDown && r.lay_requests == 1);
    r.run(100);
    CHECK(r.balance == 0 && r.pc.state() == State::Blocked && r.pc.reason() == Reason::RcLost);
    r.in.rc_ok = true; r.run(100);
    CHECK(r.pc.state() == State::Blocked && r.pc.reason() == Reason::CycleSd && r.hop_requests == 2);
    r.in.stand = false; r.run(3);
    CHECK(r.pc.state() == State::Flat);
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 300) && r.hop_requests == 3);
}

static void leverStallGivesUpHoldingThePose() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.in.tilt = -170.0f; r.run(60);
    r.in.stand = true;
    r.until(State::SelfRighting, 200);
    r.run(200);
    r.stalled_arms = true;
    CHECK(r.until(State::GaveUp, 200));
    CHECK(r.pc.reason() == Reason::LeverFault);
    r.step();
    CHECK(!r.out.arms_own);   // the arm controller holds the measured pose
}

static void flatMacros() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.run(40);
    r.press(1);                                            // JUMP
    CHECK(r.pc.state() == State::Macro && r.pc.macro() == Id::Jump && r.out.arms_own);
    CHECK(r.until(State::Settling, 400));
    CHECK(r.pc.lastMacro() == Id::Jump && r.pc.lastResult() == macros::Result::Done);
    CHECK(r.until(State::Flat, 200));
    // SD on during a flat macro: the macro stops (arms home), then the robot stands.
    r.run(40);
    r.press(6);                                            // PUSH-UPS
    CHECK(r.pc.state() == State::Macro);
    r.run(30);
    r.in.stand = true;
    CHECK(r.until(State::Balancing, 600));
    CHECK(r.pc.lastResult() == macros::Result::AbortPosture);
    // Flat-only macro while balancing is refused; standing twirl injects pilot input.
    r.run(60);
    r.press(1);
    CHECK(r.pc.state() == State::Balancing && r.pc.lastResult() == macros::Result::Refused);
    r.press(3);
    CHECK(r.pc.state() == State::Macro && r.out.pilot_inject && r.out.pilot_turn > 0);
    r.in.stand = false; r.step();
    CHECK(r.pc.state() == State::LayingDown && r.out.balance_request);
    CHECK(r.pc.lastResult() == macros::Result::AbortPosture);
    CHECK(r.until(State::Flat, 400));
}

static void flipOverAndBack() {
    Robot r;
    r.in.master = true; r.until(State::Flat, 100);
    r.run(40);
    r.press(2);                                            // FLIP
    CHECK(r.pc.state() == State::Flipping && r.out.arms_own && !r.out.drive_release);
    CHECK(std::string(r.pc.label()) == "FLIP");
    float min_left = 99;
    for (int i = 0; i < 5000 && r.pc.state() == State::Flipping; ++i) {
        r.step();
        if (r.out.arms_own) min_left = std::fmin(min_left, r.out.arm_left - r.fwd_l);
        CHECK(r.in.drive_armed || r.pc.state() != State::Flipping);   // rear wheels hold the pivot
    }
    CHECK(min_left < -1.9f);
    CHECK(r.pc.state() == State::SelfRighting && r.in.tilt < -150);
    CHECK(r.until(State::Settling, 5000));
    CHECK(std::fabs(r.in.tilt) < 5);
    CHECK(r.until(State::Flat, 400));
    CHECK(r.hop_requests == 0);
    // On its back with SD off: FLIP self-rights only.
    r.in.tilt = -165.0f; r.run(60);
    CHECK(r.pc.state() == State::OnBack);
    r.press(2);
    CHECK(r.pc.state() == State::SelfRighting);
    CHECK(r.until(State::Flat, 6000) && r.hop_requests == 0);
}

int main() {
    standAndLay();
    armingWithSdUpNeedsCycle();
    fallsRetryThenGiveUp();
    longBalanceResetsAttempts();
    fallOntoBackSelfRightsThenStands();
    proppedAfterLoweringFaultLowersOnArms();
    manualProppingIsLeftAlone();
    blockers();
    rcLossDropsSequences();
    rcLossWhileStandingFollowsTheRideThrough();
    leverStallGivesUpHoldingThePose();
    flatMacros();
    flipOverAndBack();
    if (failures) { std::printf("%d failure(s)\n", failures); return 1; }
    std::printf("test_posture: all passed\n");
    return 0;
}
