// RC source arbitration rules (src/rc_source.h; docs/LINK_PROTOCOL.md).
#include <cstdio>
#include <cstdlib>
#include <thread>
#include "rc_source.h"

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

using namespace rc_source;
using hoplink::RcReason;
using hoplink::RcSource;

static Inputs eligible() {
    Inputs in;
    in.now_ms = 1000;
    in.all_disarmed = true;
    in.idle = true;
    in.link_connected = in.link_authenticated = true;
    in.link_frame_valid = true;
    in.link_frame_age_ms = 20;
    return in;
}

static Arbiter granted(Inputs in = eligible()) {
    Arbiter a;
    in.take_request = true;
    const Outputs out = a.update(in);
    CHECK(out.changed && out.reset_edges && !out.force_disarm && out.report);
    CHECK(out.reason == RcReason::Granted && a.source() == RcSource::Link);
    return a;
}

static void testDenials() {
    struct Case { void (*mutate)(Inputs&); RcReason reason; };
    const Case cases[] = {
        {[](Inputs& i) { i.link_authenticated = false; }, RcReason::DeniedUnauthorized},
        {[](Inputs& i) { i.link_connected = false; }, RcReason::DeniedUnauthorized},
        {[](Inputs& i) { i.all_disarmed = false; }, RcReason::DeniedArmed},
        {[](Inputs& i) { i.idle = false; }, RcReason::DeniedBusy},
        {[](Inputs& i) { i.link_frame_valid = false; }, RcReason::DeniedNoFrame},
        {[](Inputs& i) { i.link_frame_age_ms = hoplink::RC_FRAME_TIMEOUT_MS + 1; }, RcReason::DeniedNoFrame},
        {[](Inputs& i) { i.link_drive_sw = true; }, RcReason::DeniedSwitchesHigh},
        {[](Inputs& i) { i.link_arms_sw = true; }, RcReason::DeniedSwitchesHigh},
        {[](Inputs& i) { i.radio_link_up = true; i.radio_drive_sw = true; }, RcReason::DeniedRadioArmed},
        {[](Inputs& i) { i.radio_link_up = true; i.radio_arms_sw = true; }, RcReason::DeniedRadioArmed},
    };
    for (const auto& c : cases) {
        Arbiter a;
        Inputs in = eligible();
        c.mutate(in);
        in.take_request = true;
        const Outputs out = a.update(in);
        CHECK(a.source() == RcSource::Radio && !out.changed && !out.force_disarm && out.report);
        CHECK(out.reason == c.reason);
    }
    // A radio that is unlinked may have stale HIGH switch values; they do not deny.
    Inputs in = eligible();
    in.radio_drive_sw = true;
    granted(in);
    // Without a take request nothing happens and nothing is reported.
    Arbiter idle;
    const Outputs out = idle.update(eligible());
    CHECK(!out.report && !out.changed && idle.source() == RcSource::Radio);
}

static void testRevocations() {
    struct Case { void (*mutate)(Inputs&); RcReason reason; };
    const Case cases[] = {
        {[](Inputs& i) { i.release_request = true; }, RcReason::Released},
        {[](Inputs& i) { i.disarm_request = true; }, RcReason::RevokedDisarm},
        {[](Inputs& i) { i.link_connected = false; }, RcReason::RevokedDisconnect},
        {[](Inputs& i) { i.link_frame_valid = false; }, RcReason::RevokedTimeout},
        {[](Inputs& i) { i.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1; }, RcReason::RevokedTimeout},
    };
    for (const auto& c : cases) {
        Arbiter a = granted();
        Inputs in = eligible();
        in.all_disarmed = false;  // armed and driving under link control
        in.idle = false;
        c.mutate(in);
        const Outputs out = a.update(in);
        CHECK(a.source() == RcSource::Radio && out.changed && out.force_disarm && out.reset_edges);
        CHECK(out.reason == c.reason);
    }
    // Stale but not yet revoked: the control task's 300 ms failsafe applies
    // first; the source remains the link until RC_REVOKE_MS.
    Arbiter a = granted();
    Inputs in = eligible();
    in.link_frame_age_ms = hoplink::RC_FRAME_TIMEOUT_MS + 50;
    CHECK(!a.update(in).changed && a.source() == RcSource::Link);
    // A new session (re-Hello, new host, reconnect) or lost authentication
    // revokes: control is never inherited without the grant checks.
    for (int variant = 0; variant < 2; ++variant) {
        Arbiter s = granted();
        Inputs next = eligible();
        if (variant == 0) next.link_session = 1;          // epoch changed
        else next.link_authenticated = false;
        next.all_disarmed = false;
        const Outputs out = s.update(next);
        CHECK(out.changed && out.force_disarm && out.reason == RcReason::RevokedDisconnect);
    }
    // Take and release queued in the same tick: release wins.
    Arbiter both;
    in = eligible();
    in.take_request = in.release_request = true;
    const Outputs tr = both.update(in);
    CHECK(both.source() == RcSource::Radio && tr.reason == RcReason::Released && !tr.changed);
    // Repeated take while in control is idempotent and reported.
    in = eligible();
    in.take_request = true;
    const Outputs again = a.update(in);
    CHECK(!again.changed && again.report && again.reason == RcReason::Granted);
    // Release with no link control is a reported no-op, never a disarm.
    Arbiter radio;
    in = eligible();
    in.release_request = true;
    const Outputs rel = radio.update(in);
    CHECK(!rel.force_disarm && rel.report && rel.reason == RcReason::Released);
}

static void testRadioOverride() {
    // Radio linked (switches LOW) at grant: any switch change revokes.
    for (int which = 0; which < 2; ++which) {
        Inputs in = eligible();
        in.radio_link_up = true;
        Arbiter a = granted(in);
        CHECK(!a.update(in).changed);
        if (which) in.radio_arms_sw = true; else in.radio_drive_sw = true;
        const Outputs out = a.update(in);
        CHECK(out.changed && out.force_disarm && out.reason == RcReason::RevokedRadioOverride);
    }
    // Radio links after the grant: first observation is a baseline, then changes revoke.
    Arbiter a = granted();
    Inputs in = eligible();
    in.radio_link_up = true;
    in.radio_drive_sw = true;   // operator already has a switch up when the link appears
    CHECK(!a.update(in).changed && a.source() == RcSource::Link);
    CHECK(!a.update(in).changed);
    in.radio_drive_sw = false;  // flick it down -> take over
    CHECK(a.update(in).reason == RcReason::RevokedRadioOverride && a.source() == RcSource::Radio);
    // Radio dropping out and relinking with different values re-baselines.
    Arbiter b = granted();
    in = eligible();
    in.radio_link_up = true;
    CHECK(!b.update(in).changed);
    in.radio_link_up = false;
    in.radio_arms_sw = true;   // values while unlinked are ignored
    CHECK(!b.update(in).changed);
    in.radio_link_up = true;
    CHECK(!b.update(in).changed && b.source() == RcSource::Link);
    in.radio_arms_sw = false;
    CHECK(b.update(in).reason == RcReason::RevokedRadioOverride);
    // Revocation takes priority order: release beats override.
    Arbiter c = granted();
    in = eligible();
    in.radio_link_up = true;
    c.update(in);
    in.radio_drive_sw = true;
    in.release_request = true;
    CHECK(c.update(in).reason == RcReason::Released);
}

static void testMailbox() {
    VirtualRcMailbox m;
    uint16_t ch[16];
    uint32_t rx = 0;
    CHECK(m.read(ch, rx) == VirtualRcMailbox::Read::NoFrame);
    const uint32_t e0 = m.sessionEpoch();
    m.setSession(true, false);
    CHECK(m.connected() && !m.authenticated() && m.sessionEpoch() == e0 + 1);
    m.setSession(true, true);
    CHECK(m.authenticated() && m.sessionEpoch() == e0 + 2);
    uint16_t in[16];
    for (int i = 0; i < 16; ++i) in[i] = static_cast<uint16_t>(hoplink::CRSF_MIN + i);
    m.write(in, 1234);
    CHECK(m.read(ch, rx) == VirtualRcMailbox::Read::Ok && rx == 1234 && ch[15] == hoplink::CRSF_MIN + 15 && m.frames() == 1);
    m.requestTake();
    CHECK(m.takeRequested() && !m.takeRequested());
    m.requestRelease();
    CHECK(m.releaseRequested() && !m.releaseRequested());
    const uint32_t v = m.stateVersion();
    m.publishState(RcSource::Link, RcReason::Granted);
    CHECK(m.stateVersion() == v + 1 && m.source() == RcSource::Link && m.reason() == RcReason::Granted);
    m.setSession(true, true);
    m.write(in, 1300);
    m.setSession(true, false);   // de-authentication (new Hello) invalidates the frame
    CHECK(m.read(ch, rx) == VirtualRcMailbox::Read::NoFrame);
    m.setSession(true, true);
    m.write(in, 1400);
    m.setSession(false, true);   // disconnect clears auth and frame validity
    CHECK(!m.authenticated() && m.read(ch, rx) == VirtualRcMailbox::Read::NoFrame);
    // Concurrent writer/reader: every successful read is internally consistent.
    VirtualRcMailbox shared;
    shared.setSession(true, true);
    std::thread writer([&] {
        uint16_t frame[16];
        for (uint16_t n = 0; n < 20000; ++n) {
            for (int i = 0; i < 16; ++i) frame[i] = static_cast<uint16_t>(hoplink::CRSF_MIN + (n % 1000));
            shared.write(frame, n);
        }
    });
    int consistent = 0;
    for (int i = 0; i < 200000; ++i) {
        uint16_t got[16];
        uint32_t t = 0;
        if (shared.read(got, t) != VirtualRcMailbox::Read::Ok) continue;
        for (int k = 1; k < 16; ++k) CHECK(got[k] == got[0]);
        CHECK(got[0] == hoplink::CRSF_MIN + (t % 1000));
        ++consistent;
    }
    writer.join();
    CHECK(consistent > 0);
    CHECK(frameAge(1000, 990) == 10 && frameAge(1000, 1003) == 0 && frameAge(5, 0xFFFFFFF0u) == 21);
    CHECK(normalize(hoplink::CRSF_MID) == 0.0f && normalize(hoplink::CRSF_MAX) == 1.0f && normalize(0) == -1.0f);
}

// Signal loss while balancing: a staleness/disconnect revoke waits until the
// robot has laid itself down; the link counts as down meanwhile. Explicit
// release, disarm and radio override still revoke at once.
static void testDeferredLinkLoss() {
    Inputs base = eligible();
    base.all_disarmed = false; base.idle = false; base.defer_link_loss = true;
    for (int variant = 0; variant < 3; ++variant) {
        Arbiter a = granted();
        Inputs in = base;
        if (variant == 0) in.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1;
        else if (variant == 1) in.link_frame_valid = false;
        else in.link_session = 7;                               // reconnect, new session
        for (int tick = 0; tick < 200; ++tick) {                // 4 s of laydown at 50 Hz
            const Outputs out = a.update(in);
            CHECK(!out.changed && !out.force_disarm && !out.report);
            CHECK(a.source() == RcSource::Link && a.revokePending());
        }
        in.take_request = true;                                 // no re-grant while pending
        CHECK(!a.update(in).report && a.revokePending());
        in.take_request = false;
        in.defer_link_loss = false;                             // balance idle: revoke now
        const Outputs out = a.update(in);
        CHECK(a.source() == RcSource::Radio && out.changed && out.force_disarm && out.report);
        CHECK(out.reason == (variant == 2 ? RcReason::RevokedDisconnect : RcReason::RevokedTimeout));
        CHECK(!a.revokePending());
    }
    // Frames resume within the same session: nothing to revoke, link is live again.
    Arbiter r = granted();
    Inputs in = base;
    in.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1;
    CHECK(!r.update(in).changed && r.revokePending());
    in.link_frame_age_ms = 20;
    const Outputs live = r.update(in);
    CHECK(!live.changed && !live.force_disarm && r.source() == RcSource::Link && !r.revokePending());
    // Explicit requests are never deferred.
    for (int variant = 0; variant < 2; ++variant) {
        Arbiter e = granted();
        Inputs x = base;
        x.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1;
        CHECK(!e.update(x).changed && e.revokePending());
        if (variant == 0) x.disarm_request = true; else x.release_request = true;
        const Outputs out = e.update(x);
        CHECK(e.source() == RcSource::Radio && out.changed && out.force_disarm && !e.revokePending());
        CHECK(out.reason == (variant == 0 ? RcReason::RevokedDisarm : RcReason::Released));
    }
    // A radio arm-switch change overrides a pending loss immediately.
    Inputs radio = eligible();
    radio.radio_link_up = true;
    Arbiter o = granted(radio);
    radio.all_disarmed = false; radio.idle = false; radio.defer_link_loss = true;
    radio.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1;
    CHECK(!o.update(radio).changed && o.revokePending());       // baseline: switches low
    radio.radio_arms_sw = true;
    const Outputs ov = o.update(radio);
    CHECK(o.source() == RcSource::Radio && ov.force_disarm && ov.reason == RcReason::RevokedRadioOverride);
    // Without deferral (idle, or nothing balancing) the old immediate revoke holds.
    Arbiter n = granted();
    Inputs now = base;
    now.defer_link_loss = false;
    now.link_frame_age_ms = hoplink::RC_REVOKE_MS + 1;
    CHECK(n.update(now).force_disarm && !n.revokePending());
}

int main() {
    testDenials();
    testRevocations();
    testRadioOverride();
    testDeferredLinkLoss();
    testMailbox();
    printf("rc_source tests passed\n");
    return 0;
}
