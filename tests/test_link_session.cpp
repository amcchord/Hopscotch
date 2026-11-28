// Robot-side link session behaviour (src/link_session.cpp) with fakes.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
#include "link_session.h"

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

using namespace hoplink;
using hoplink_robot::LinkSession;

struct Sent { Type type; uint8_t seq; std::vector<uint8_t> payload; };

struct FakeTransport : hoplink_robot::LinkTransport {
    std::vector<Sent> sent;
    int busy_every = 0, calls = 0;   // refuse every Nth send
    bool busy = false, disconnected = false;
    uint16_t mtu_value = PREFERRED_MTU;
    bool send(const uint8_t* f, size_t n) override {
        ++calls;
        if (busy || (busy_every && calls % busy_every == 0)) return false;
        sent.push_back({static_cast<Type>(f[0]), f[1], std::vector<uint8_t>(f + 2, f + n)});
        return true;
    }
    uint16_t mtu() const override { return mtu_value; }
    void disconnect() override { disconnected = true; }
    std::vector<Sent> take(Type t) {
        std::vector<Sent> out, rest;
        for (auto& s : sent) (s.type == t ? out : rest).push_back(s);
        sent = rest;
        return out;
    }
    template <typename T> T last(Type t) {
        auto v = take(t);
        CHECK(!v.empty());
        T msg{};
        CHECK(readPayload(v.back().payload.data(), v.back().payload.size(), msg));
        return msg;
    }
};

struct FakeRobot : hoplink_robot::LinkRobot {
    uint32_t now = 1000;
    bool connected = false, authed = false, disarmed = false, take = false, release = false;
    int rc_frames = 0, rc_rejects = 0;
    uint32_t rc_version = 0;
    std::deque<std::pair<uint16_t, std::vector<uint8_t>>> live;
    std::vector<uint8_t> log, ota;
    bool log_held = false, ota_open = false, ota_ended = false, ota_aborted = false;
    Code log_code = Code::Ok, marker_code = Code::NotAllowed;
    std::string note_text;
    uint32_t nowMs() override { return now; }
    void randomBytes(uint8_t* out, size_t n) override { for (size_t i = 0; i < n; ++i) out[i] = static_cast<uint8_t>(i * 7 + 1); }
    const char* token() override { return "secret"; }
    void identity(HelloRsp& r) override { r.telemetry_schema = 13; r.sample_size = 240; copyText(r.slot, sizeof(r.slot), "app0"); }
    bool status(Status& s) override { s.uptime_ms = now; copyText(s.state_name, sizeof(s.state_name), "IDLE"); return true; }
    void disarm() override { disarmed = true; }
    Code marker() override { return marker_code; }
    Code note(const char* t) override { note_text = t; return Code::Ok; }
    void rcFrame(const uint16_t*) override { ++rc_frames; }
    void rcReject() override { ++rc_rejects; }
    void rcTake() override { take = true; }
    void rcRelease() override { release = true; }
    void sessionChanged(bool c, bool a) override { connected = c; authed = a; }
    bool rcState(uint32_t& v, RcStateMsg& out) override {
        if (v == rc_version) return false;
        v = rc_version; out.source = 1; out.reason = 1; return true;
    }
    bool peekLiveSample(uint16_t& i, uint8_t s[240]) override {
        if (live.empty()) return false;
        i = live.front().first; memcpy(s, live.front().second.data(), 240); return true;
    }
    void popLiveSample() override { live.pop_front(); }
    bool nextRunEvent(RunEventMsg&) override { return false; }
    Code snapshotLog(const uint8_t*& d, size_t& n) override {
        if (log_code != Code::Ok) return log_code;
        log_held = true; d = log.data(); n = log.size(); return Code::Ok;
    }
    void releaseLog() override { log_held = false; }
    Code otaBegin(uint32_t size, char* reason, size_t n) override {
        if (size > 4u << 20) { snprintf(reason, n, "too big"); return Code::BadArgument; }
        ota_open = true; ota.clear(); return Code::Ok;
    }
    bool otaWrite(const uint8_t* d, size_t n) override { ota.insert(ota.end(), d, d + n); return true; }
    Code otaEnd(char* reason, size_t n) override { ota_ended = true; snprintf(reason, n, "ok"); return Code::Ok; }
    void otaAbort(const char*) override { ota_aborted = true; ota_open = false; }
};

struct Rig {
    FakeRobot robot;
    FakeTransport tx;
    LinkSession session{robot, tx};
    uint8_t seq = 0;
    Rig() { session.onConnect(); }
    void send(Type t, const void* p = nullptr, size_t n = 0) {
        uint8_t f[MAX_FRAME];
        const size_t len = buildFrame(f, sizeof(f), t, seq++, p, n);
        CHECK(len);
        session.onFrame(f, len);
    }
    ResultMsg result() { return tx.last<ResultMsg>(Type::Result); }
    void authenticate() {
        send(Type::Hello);
        auto rsp = tx.last<HelloRsp>(Type::HelloRsp);
        uint8_t msg[64];
        const size_t ctx = strlen(AUTH_CONTEXT);
        memcpy(msg, AUTH_CONTEXT, ctx);
        memcpy(msg + ctx, rsp.nonce, NONCE_SIZE);
        Auth a;
        hmacSha256(reinterpret_cast<const uint8_t*>("secret"), 6, msg, ctx + NONCE_SIZE, a.hmac);
        send(Type::Auth, &a, sizeof(a));
        CHECK(result().code == static_cast<uint8_t>(Code::Ok) && session.authenticated() && robot.authed);
    }
};

static void testAuthentication() {
    Rig r;
    CHECK(r.robot.connected && !r.robot.authed);
    Auth bad{};
    r.send(Type::Auth, &bad, sizeof(bad));
    CHECK(r.result().code == static_cast<uint8_t>(Code::NotAllowed));   // Hello first
    r.send(Type::Hello);
    const auto rsp = r.tx.last<HelloRsp>(Type::HelloRsp);
    CHECK(rsp.protocol_version == PROTOCOL_VERSION && rsp.mtu == PREFERRED_MTU && rsp.authenticated == 0 && rsp.telemetry_schema == 13);
    for (int i = 0; i < 4; ++i) {
        r.send(Type::Auth, &bad, sizeof(bad));
        CHECK(r.result().code == static_cast<uint8_t>(Code::Unauthorized) && !r.tx.disconnected);
    }
    r.send(Type::Auth, &bad, sizeof(bad));
    CHECK(r.tx.disconnected && !r.session.authenticated());
    Rig ok;
    ok.authenticate();
    StreamCfg cfg{10, 0, 0};
    ok.send(Type::StreamCfg, &cfg, sizeof(cfg));
    CHECK(ok.result().code == 0);
    // A new Hello (another host process) starts a fresh, unauthenticated session.
    ok.send(Type::Hello);
    CHECK(ok.tx.last<HelloRsp>(Type::HelloRsp).authenticated == 0);
    CHECK(!ok.session.authenticated() && !ok.robot.authed && ok.robot.connected);
    ok.robot.now += 1000;
    ok.session.poll();
    CHECK(ok.tx.take(Type::Status).empty());        // the old stream stopped
    ok.authenticate();
}

static void testUnauthenticatedLimits() {
    Rig r;
    r.send(Type::StatusReq);
    CHECK(r.tx.take(Type::Status).size() == 1);
    StreamCfg cfg{10, 1, 0};
    r.send(Type::StreamCfg, &cfg, sizeof(cfg));
    CHECK(r.result().code == static_cast<uint8_t>(Code::Unauthorized));
    RcFrame f{};
    for (auto& c : f.channels) c = CRSF_MID;
    r.send(Type::RcFrame, &f, sizeof(f));
    CHECK(r.robot.rc_frames == 0 && r.tx.sent.empty());   // silently refused, no reply flood
    r.send(Type::RcTake);
    const auto st = r.tx.last<RcStateMsg>(Type::RcState);
    CHECK(st.reason == static_cast<uint8_t>(RcReason::DeniedUnauthorized) && !r.robot.take);
    for (Type t : {Type::LogInfoReq, Type::OtaBegin, Type::Marker, Type::Note, Type::RcRelease}) {
        r.send(t);
        CHECK(r.result().code == static_cast<uint8_t>(Code::Unauthorized));
    }
    r.send(Type::Disarm);   // stopping is always allowed
    CHECK(r.robot.disarmed && r.result().code == static_cast<uint8_t>(Code::Ok));
    r.send(static_cast<Type>(0x7E));
    CHECK(r.result().code == static_cast<uint8_t>(Code::Unauthorized));
}

static void testControlAndStreaming() {
    Rig r;
    r.authenticate();
    RcFrame f{};
    for (auto& c : f.channels) c = CRSF_MID;
    r.send(Type::RcFrame, &f, sizeof(f));
    f.channels[3] = CRSF_MAX + 1;
    r.send(Type::RcFrame, &f, sizeof(f));
    r.send(Type::RcFrame, &f, 10);
    CHECK(r.robot.rc_frames == 1 && r.robot.rc_rejects == 2 && r.session.stats().rc_rejected == 2);
    r.send(Type::RcTake);
    r.send(Type::RcRelease);
    CHECK(r.robot.take && r.robot.release);
    r.robot.rc_version = 5;
    r.session.poll();
    CHECK(r.tx.take(Type::RcState).size() == 1);
    r.session.poll();
    CHECK(r.tx.take(Type::RcState).empty());
    Note note{};
    copyText(note.text, sizeof(note.text), "push test 3");
    r.send(Type::Note, &note, sizeof(note));
    CHECK(r.robot.note_text == "push test 3" && r.result().code == 0);
    r.send(Type::Marker);
    CHECK(r.result().code == static_cast<uint8_t>(Code::NotAllowed));
    // Status stream at 10 Hz and live samples with backpressure.
    StreamCfg cfg{50, 1, 0};
    r.send(Type::StreamCfg, &cfg, sizeof(cfg));
    CHECK(r.result().code == 0);
    for (uint16_t i = 0; i < 20; ++i) r.robot.live.emplace_back(i, std::vector<uint8_t>(240, static_cast<uint8_t>(i)));
    int statuses = 0;
    for (int ms = 0; ms < 1000; ms += 5) {
        r.robot.now += 5;
        r.tx.busy = (ms / 5) % 3 == 0;
        r.session.poll();
        statuses += static_cast<int>(r.tx.take(Type::Status).size());
    }
    CHECK(statuses >= 15 && statuses <= 21);   // clamped to 20 Hz
    auto live = r.tx.take(Type::LiveSample);
    CHECK(live.size() == 20 && r.robot.live.empty());
    for (size_t i = 0; i < live.size(); ++i) {
        CHECK(live[i].payload.size() == MAX_PAYLOAD);
        CHECK(live[i].payload[0] == i && live[i].payload[2] == i);   // index then sample bytes, in order
    }
    // Live samples need the full MTU.
    Rig small;
    small.tx.mtu_value = 185;
    small.authenticate();
    small.send(Type::StreamCfg, &cfg, sizeof(cfg));
    CHECK(small.result().code == static_cast<uint8_t>(Code::Unsupported));
}

static std::vector<uint8_t> fakeLog(size_t samples) {
    std::vector<uint8_t> log(388 + 240 * samples);
    for (size_t i = 0; i < log.size(); ++i) log[i] = static_cast<uint8_t>(i * 31 + 7);
    const uint32_t magic = 0x324C4142, count = static_cast<uint32_t>(samples), start = 111, end = 222;
    const uint16_t schema = 13, header = 388, size = 240;
    memcpy(&log[0], &magic, 4); memcpy(&log[4], &schema, 2); memcpy(&log[6], &header, 2);
    memcpy(&log[8], &size, 2); memcpy(&log[12], &count, 4); memcpy(&log[16], &start, 4); memcpy(&log[20], &end, 4);
    return log;
}

static void testLogDownload() {
    Rig r;
    r.authenticate();
    r.robot.log = fakeLog(500);
    LogRead early{1, 0, 1000};
    r.send(Type::LogRead, &early, sizeof(early));
    CHECK(r.result().code == static_cast<uint8_t>(Code::NoData));
    r.send(Type::LogInfoReq);
    const auto info = r.tx.last<LogInfo>(Type::LogInfo);
    CHECK(info.size == r.robot.log.size() && info.schema == 13 && info.header_size == 388 && info.sample_size == 240);
    CHECK(info.sample_count == 500 && info.start_uptime_ms == 111 && info.end_uptime_ms == 222);
    CHECK(info.crc32 == crc32(r.robot.log.data(), r.robot.log.size()) && r.robot.log_held);
    // Read everything in windows while the radio intermittently refuses frames.
    std::vector<uint8_t> got(info.size, 0);
    std::vector<bool> seen(info.size, false);
    r.tx.busy_every = 4;
    for (uint32_t off = 0; off < info.size; off += LOG_MAX_READ) {
        LogRead rd{info.snapshot_id, off, LOG_MAX_READ};
        r.send(Type::LogRead, &rd, sizeof(rd));
        for (int i = 0; i < 2000 && r.tx.take(Type::LogDone).empty(); ++i) {
            for (auto& d : r.tx.take(Type::LogData)) {
                uint32_t at;
                memcpy(&at, d.payload.data(), 4);
                const size_t n = d.payload.size() - 4;
                CHECK(n <= MAX_CHUNK && at + n <= info.size);
                memcpy(&got[at], d.payload.data() + 4, n);
                for (size_t k = 0; k < n; ++k) { CHECK(!seen[at + k]); seen[at + k] = true; }
            }
            r.session.poll();
        }
        for (auto& d : r.tx.take(Type::LogData)) {
            uint32_t at; memcpy(&at, d.payload.data(), 4);
            memcpy(&got[at], d.payload.data() + 4, d.payload.size() - 4);
            for (size_t k = 0; k < d.payload.size() - 4; ++k) seen[at + k] = true;
        }
    }
    r.tx.busy_every = 0;
    CHECK(got == r.robot.log);
    for (bool s : seen) CHECK(s);
    LogRead stale{info.snapshot_id + 1, 0, 10};
    r.send(Type::LogRead, &stale, sizeof(stale));
    CHECK(r.result().code == static_cast<uint8_t>(Code::NoData));
    LogRead huge{info.snapshot_id, 0, LOG_MAX_READ + 1};
    r.send(Type::LogRead, &huge, sizeof(huge));
    CHECK(r.result().code == static_cast<uint8_t>(Code::BadArgument));
    r.send(Type::LogRelease);
    CHECK(!r.robot.log_held && r.result().code == 0);
    r.robot.log_code = Code::NotAllowed;
    r.send(Type::LogInfoReq);
    CHECK(r.result().code == static_cast<uint8_t>(Code::NotAllowed));
    // Disconnect releases the snapshot.
    r.robot.log_code = Code::Ok;
    r.send(Type::LogInfoReq);
    CHECK(r.robot.log_held);
    r.session.onDisconnect();
    CHECK(!r.robot.log_held && !r.robot.connected);
}

static void sendChunk(Rig& r, uint32_t offset, const std::vector<uint8_t>& image, size_t n) {
    uint8_t payload[MAX_PAYLOAD];
    memcpy(payload, &offset, 4);
    memcpy(payload + 4, image.data() + offset, n);
    r.send(Type::OtaData, payload, 4 + n);
}

static void testOta() {
    std::vector<uint8_t> image(50000);
    for (size_t i = 0; i < image.size(); ++i) image[i] = static_cast<uint8_t>(i * 13);
    image[0] = 0xE9;
    OtaBegin b{};
    b.size = static_cast<uint32_t>(image.size());
    Sha256::hash(image.data(), image.size(), b.sha256);
    {
        Rig r;
        r.authenticate();
        r.send(Type::OtaBegin, &b, sizeof(b));
        CHECK(r.robot.ota_open && r.tx.last<OtaAck>(Type::OtaAck).next_offset == 0);
        r.send(Type::OtaBegin, &b, sizeof(b));
        CHECK(r.result().code == static_cast<uint8_t>(Code::Busy));
        r.send(Type::LogInfoReq);
        CHECK(r.result().code == static_cast<uint8_t>(Code::Busy));
        uint32_t off = 0;
        int gaps = 0, ok_acks = 0;
        while (off < image.size()) {
            const size_t n = std::min<size_t>(MAX_CHUNK, image.size() - off);
            if (off == 238 * 30 && gaps == 0) {
                // Lose one chunk: later chunks produce exactly one rewind request.
                ok_acks += static_cast<int>(r.tx.take(Type::OtaAck).size());
                sendChunk(r, off + 238, image, 238);
                sendChunk(r, off + 476, image, 238);
                const auto acks = r.tx.take(Type::OtaAck);
                CHECK(acks.size() == 1);
                OtaAck a; readPayload(acks[0].payload.data(), acks[0].payload.size(), a);
                CHECK(a.code == static_cast<uint8_t>(Code::Busy) && a.next_offset == off);
                ++gaps;
            }
            sendChunk(r, off, image, n);
            if (off > 0 && off % 4760 == 0) sendChunk(r, off - 238, image, 238);   // duplicate: ignored
            off += static_cast<uint32_t>(n);
        }
        auto acks = r.tx.take(Type::OtaAck);
        ok_acks += static_cast<int>(acks.size());
        CHECK(gaps == 1 && ok_acks >= static_cast<int>(image.size() / OTA_ACK_INTERVAL));
        OtaAck lastAck; readPayload(acks.back().payload.data(), acks.back().payload.size(), lastAck);
        CHECK(lastAck.next_offset == image.size() && lastAck.code == 0);
        // The final ack is "lost": resending any chunk reports the position once.
        sendChunk(r, 238, image, 238);
        sendChunk(r, 476, image, 238);
        const auto reacks = r.tx.take(Type::OtaAck);
        CHECK(reacks.size() == 1);
        OtaAck re; readPayload(reacks[0].payload.data(), reacks[0].payload.size(), re);
        CHECK(re.next_offset == image.size() && re.code == 0);
        r.send(Type::OtaEnd);
        const auto res = r.tx.last<OtaResult>(Type::OtaResult);
        CHECK(res.code == 0 && r.robot.ota_ended && !r.robot.ota_aborted && r.robot.ota == image);
        CHECK(!r.session.otaActive());
    }
    {   // Wrong hash: aborted, reported.
        Rig r;
        r.authenticate();
        OtaBegin wrong = b;
        wrong.sha256[0] ^= 1;
        r.send(Type::OtaBegin, &wrong, sizeof(wrong));
        for (uint32_t off = 0; off < image.size(); off += MAX_CHUNK)
            sendChunk(r, off, image, std::min<size_t>(MAX_CHUNK, image.size() - off));
        r.send(Type::OtaEnd);
        const auto res = r.tx.last<OtaResult>(Type::OtaResult);
        CHECK(res.code == static_cast<uint8_t>(Code::Failed) && r.robot.ota_aborted && !r.robot.ota_ended);
    }
    {   // Early end, data beyond size, idle timeout and disconnect all abort.
        Rig r;
        r.authenticate();
        r.send(Type::OtaBegin, &b, sizeof(b));
        sendChunk(r, 0, image, 100);
        r.send(Type::OtaEnd);
        CHECK(r.tx.last<OtaResult>(Type::OtaResult).code == static_cast<uint8_t>(Code::BadArgument) && r.robot.ota_aborted);
        r.robot.ota_aborted = false;
        r.send(Type::OtaData, "\0\0\0\0abc", 7);
        CHECK(r.result().code == static_cast<uint8_t>(Code::NotAllowed));
        r.send(Type::OtaData, "\0\0\0\0abc", 7);
        CHECK(r.tx.take(Type::Result).empty());   // reported once, not per frame
        r.send(Type::OtaBegin, &b, sizeof(b));
        r.robot.now += OTA_IDLE_TIMEOUT_MS + 1;
        r.session.poll();
        CHECK(r.tx.last<OtaResult>(Type::OtaResult).code == static_cast<uint8_t>(Code::Timeout) && r.robot.ota_aborted);
        r.robot.ota_aborted = false;
        r.send(Type::OtaBegin, &b, sizeof(b));
        r.session.onDisconnect();
        CHECK(r.robot.ota_aborted && !r.session.otaActive());
    }
}

static void testReplyQueue() {
    Rig r;
    r.authenticate();
    r.tx.busy = true;
    for (int i = 0; i < 5; ++i) r.send(Type::Ping, "\x01\0\0\0\x02\0\0\0", 8);
    r.send(Type::StatusReq);
    CHECK(r.tx.sent.empty());
    r.tx.busy = false;
    r.session.poll();
    CHECK(r.tx.sent.size() == 6 && r.tx.sent[0].type == Type::Pong && r.tx.sent[5].type == Type::Status);
    for (size_t i = 1; i < r.tx.sent.size(); ++i) CHECK(static_cast<uint8_t>(r.tx.sent[i].seq - r.tx.sent[i - 1].seq) == 1);
    // Overflow is counted, never blocks.
    r.tx.busy = true;
    for (int i = 0; i < 40; ++i) r.send(Type::StatusReq);
    CHECK(r.session.stats().reply_drops > 0);
    // Frames while disconnected are ignored.
    r.session.onDisconnect();
    r.tx.busy = false;
    r.tx.sent.clear();
    r.send(Type::StatusReq);
    r.session.poll();
    CHECK(r.tx.sent.empty());
}

int main() {
    testAuthentication();
    testUnauthenticatedLimits();
    testControlAndStreaming();
    testLogDownload();
    testOta();
    testReplyQueue();
    printf("link session tests passed\n");
    return 0;
}
