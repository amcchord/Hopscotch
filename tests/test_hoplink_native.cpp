// Native tests for the shared link protocol (lib/hoplink). With --vectors it
// prints JSON test vectors that tests/test_hoplink_protocol.py decodes with the
// Python mirror, keeping both implementations byte-for-byte compatible.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>
#include "hoplink.h"
#include "hoplink_sha256.h"

#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); std::exit(1); } } while (0)

using namespace hoplink;

static std::string hex(const void* data, size_t n) {
    static const char* d = "0123456789abcdef";
    std::string out;
    const auto* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < n; ++i) { out += d[p[i] >> 4]; out += d[p[i] & 15]; }
    return out;
}

static std::vector<uint8_t> roundTrip(const std::vector<uint8_t>& in) {
    std::vector<uint8_t> enc(in.size() + in.size() / 254 + 2), dec(in.size() + 8);
    const size_t n = cobsEncode(in.data(), in.size(), enc.data(), enc.size());
    CHECK(n > 0);
    for (size_t i = 0; i < n; ++i) CHECK(enc[i] != 0);
    const long m = cobsDecode(enc.data(), n, dec.data(), dec.size());
    CHECK(m == static_cast<long>(in.size()));
    dec.resize(static_cast<size_t>(m));
    return dec;
}

static void testChecksums() {
    const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc16(check, 9) == 0x29B1);
    CHECK(crc32(check, 9) == 0xCBF43926u);
    CHECK(crc32(check + 4, 5, crc32(check, 4)) == 0xCBF43926u);   // running checksum
    uint8_t digest[32];
    Sha256::hash("abc", 3, digest);
    CHECK(hex(digest, 32) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    Sha256::hash("", 0, digest);
    CHECK(hex(digest, 32) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    // FIPS 180-4 two-block message and a long input crossing many blocks.
    const char* two = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    Sha256::hash(two, strlen(two), digest);
    CHECK(hex(digest, 32) == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    Sha256 s;
    const std::string thousand(1000, 'a');
    for (int i = 0; i < 1000; ++i) s.update(thousand.data(), thousand.size());
    s.finish(digest);
    CHECK(hex(digest, 32) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");  // 10^6 x 'a'
    // RFC 4231 test case 2.
    const char* key = "Jefe";
    const char* msg = "what do ya want for nothing?";
    hmacSha256(reinterpret_cast<const uint8_t*>(key), 4, reinterpret_cast<const uint8_t*>(msg), strlen(msg), digest);
    CHECK(hex(digest, 32) == "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    // RFC 4231 test case 6 (key longer than one block).
    std::vector<uint8_t> long_key(131, 0xaa);
    const char* msg6 = "Test Using Larger Than Block-Size Key - Hash Key First";
    hmacSha256(long_key.data(), long_key.size(), reinterpret_cast<const uint8_t*>(msg6), strlen(msg6), digest);
    CHECK(hex(digest, 32) == "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
    uint8_t other[32];
    memcpy(other, digest, 32);
    CHECK(equalDigest(digest, other, 32));
    other[31] ^= 1;
    CHECK(!equalDigest(digest, other, 32));
}

static void testCobs() {
    CHECK(roundTrip({}).empty());
    CHECK(roundTrip({0}) == std::vector<uint8_t>({0}));
    CHECK(roundTrip({0, 0}) == std::vector<uint8_t>({0, 0}));
    for (size_t len : {1u, 253u, 254u, 255u, 508u, 600u}) {
        std::vector<uint8_t> v(len);
        for (size_t i = 0; i < len; ++i) v[i] = static_cast<uint8_t>(1 + i % 255);
        CHECK(roundTrip(v) == v);
    }
    // Canonical encoding: a 254-byte non-zero run has no trailing code byte.
    std::vector<uint8_t> run(254, 7), enc(260);
    CHECK(cobsEncode(run.data(), run.size(), enc.data(), enc.size()) == 255);
    CHECK(enc[0] == 0xFF);
    std::mt19937 rng(42);
    for (int trial = 0; trial < 2000; ++trial) {
        std::vector<uint8_t> v(rng() % 300);
        for (auto& b : v) b = (rng() % 4 == 0) ? 0 : static_cast<uint8_t>(rng());
        CHECK(roundTrip(v) == v);
    }
    uint8_t out[8];
    const uint8_t bad[] = {0x05, 0x01};       // truncated block
    CHECK(cobsDecode(bad, 2, out, sizeof(out)) == -1);
    const uint8_t zero[] = {0x02, 0x00};      // embedded zero
    CHECK(cobsDecode(zero, 2, out, sizeof(out)) == -1);
    CHECK(cobsEncode(run.data(), run.size(), enc.data(), 255) == 0);  // capacity check
}

static void testPackets() {
    PacketDecoder dec;
    std::mt19937 rng(7);
    uint8_t wire[MAX_PACKET_WIRE];
    for (int trial = 0; trial < 500; ++trial) {
        uint8_t body[MAX_FRAME];
        const size_t len = trial == 0 ? MAX_FRAME : rng() % (MAX_FRAME + 1);
        for (size_t i = 0; i < len; ++i) body[i] = static_cast<uint8_t>(rng());
        const uint8_t chan = trial % 2 ? CHAN_BRIDGE : CHAN_LINK;
        const size_t n = encodePacket(chan, body, len, wire, sizeof(wire));
        CHECK(n > 0 && n <= MAX_PACKET_WIRE && wire[n - 1] == 0);
        bool got = false;
        for (size_t i = 0; i < n; ++i) {
            const bool done = dec.feed(wire[i]);
            CHECK(done == (i == n - 1));
            got |= done;
        }
        CHECK(got && dec.chan() == chan && dec.length() == len && memcmp(dec.body(), body, len) == 0);
    }
    CHECK(dec.errors() == 0);
    // Corruption is detected and the decoder resynchronizes at the delimiter.
    const uint8_t body[] = {0x10, 0x01};
    size_t n = encodePacket(CHAN_LINK, body, 2, wire, sizeof(wire));
    wire[1] ^= 0x40;
    bool any = false;
    for (size_t i = 0; i < n; ++i) any |= dec.feed(wire[i]);
    CHECK(!any && dec.errors() == 1);
    n = encodePacket(CHAN_LINK, body, 2, wire, sizeof(wire));
    for (size_t i = 0; i < n; ++i) any |= dec.feed(wire[i]);
    CHECK(any && dec.length() == 2);
    // Oversized garbage without delimiters is bounded and counted.
    for (int i = 0; i < 2000; ++i) dec.feed(0x55);
    CHECK(!dec.feed(0) && dec.errors() == 2);
    CHECK(!dec.feed(0));   // idle delimiters are not errors
    CHECK(dec.errors() == 2);
    CHECK(encodePacket(CHAN_LINK, wire, MAX_FRAME + 1, wire, sizeof(wire)) == 0);
}

static void testFrames() {
    uint8_t frame[MAX_FRAME];
    Ping ping{0x01020304, 0x0A0B0C0D};
    const size_t n = buildFrame(frame, sizeof(frame), Type::Ping, 9, &ping, sizeof(ping));
    CHECK(n == 10 && frame[0] == 0x03 && frame[1] == 9 && frame[2] == 0x04 && frame[5] == 0x01);
    uint8_t big[MAX_PAYLOAD + 1] = {};
    CHECK(buildFrame(frame, sizeof(frame), Type::Text, 0, big, sizeof(big)) == 0);
    StreamCfg cfg;
    const uint8_t short_cfg[] = {5, 1};
    CHECK(readPayload(short_cfg, 2, cfg, 2) && cfg.status_hz == 5 && cfg.live_samples == 1 && cfg.reserved == 0);
    CHECK(!readPayload(short_cfg, 2, ping));
    char text[4];
    copyText(text, sizeof(text), "hello");
    CHECK(strcmp(text, "hel") == 0);
    CHECK(validChannel(CRSF_MIN) && validChannel(CRSF_MAX) && !validChannel(CRSF_MIN - 1) && !validChannel(CRSF_MAX + 1));
}

// Deterministic messages with distinctive values, emitted for Python.
static void printVectors() {
    printf("{\n");
    auto emit = [](const char* name, const void* p, size_t n, bool last = false) {
        printf("  \"%s\": \"%s\"%s\n", name, hex(p, n).c_str(), last ? "" : ",");
    };
    Hello h{}; h.protocol_version = 1; h.client_kind = 1; copyText(h.client_name, sizeof(h.client_name), "core2-bridge");
    emit("Hello", &h, sizeof(h));
    HelloRsp r{};
    r.protocol_version = 1; r.telemetry_schema = 13; r.sample_size = 240; r.capabilities = 0x7F;
    for (int i = 0; i < 16; ++i) r.nonce[i] = static_cast<uint8_t>(0xA0 + i);
    copyText(r.firmware, sizeof(r.firmware), "hopscotch");
    copyText(r.git_sha, sizeof(r.git_sha), "491df85f41+dirty");
    copyText(r.build, sizeof(r.build), "Nov 28 2026 17:00:00");
    copyText(r.slot, sizeof(r.slot), "app1");
    r.uptime_ms = 123456789;
    for (int i = 0; i < CHANNEL_SLOTS; ++i) r.channel_map[i] = static_cast<uint8_t>(i + 1);
    r.mtu = 247; r.authenticated = 1; r.rc_source = 1;
    emit("HelloRsp", &r, sizeof(r));
    ResultMsg res{}; res.for_type = 0x24; res.for_seq = 200; res.code = 4; copyText(res.text, sizeof(res.text), "not balancing");
    emit("Result", &res, sizeof(res));
    Status s{};
    s.uptime_ms = 4000000000u; s.snapshot_seq = 77; s.flags = ST_DRIVE_ARMED | ST_BALANCE_ACTIVE | ST_AUTHENTICATED;
    s.rc_source = 1; s.balance_state = 2; s.rssi = -61; s.lq = 99; s.rc_age_ms = 18;
    s.tilt = 89.5f; s.rate = -1.25f; s.setpoint = 90.0f; s.voltage = 24.2f; s.current = 3.5f;
    s.inner_fault = 0x8001; s.log_samples = 1234; s.balance_max_us = 5100; s.control_max_us = 5200; s.free_heap = 180000;
    for (int i = 0; i < 6; ++i) {
        s.motors[i].id = static_cast<uint8_t>(i < 4 ? 10 * (i + 1) : i - 3);
        s.motors[i].flags = 3; s.motors[i].error = static_cast<uint16_t>(i); s.motors[i].age_ms = static_cast<uint16_t>(4 + i);
        s.motors[i].temp_c10 = static_cast<int16_t>(315 + i); s.motors[i].pos = 1.5f * i; s.motors[i].vel = -0.5f * i; s.motors[i].torque = 0.25f * i;
    }
    for (int i = 0; i < 16; ++i) s.channels[i] = static_cast<uint16_t>(CRSF_MIN + 100 * i);
    copyText(s.state_name, sizeof(s.state_name), "BALANCING");
    copyText(s.end_reason, sizeof(s.end_reason), "none");
    s.boot_health = BOOT_MARKED_VALID;
    s.posture = static_cast<uint8_t>(4 | (3 << 5));   // balancing, TWIRL
    emit("Status", &s, sizeof(s));
    RunEventMsg e{}; e.kind = 3; e.marker = 4; e.run_id = 9; e.uptime_ms = 55555; copyText(e.text, sizeof(e.text), "link marker");
    emit("RunEvent", &e, sizeof(e));
    RcFrame f{}; for (int i = 0; i < 16; ++i) f.channels[i] = static_cast<uint16_t>(CRSF_MAX - i); f.counter = 250; f.flags = 1;
    emit("RcFrame", &f, sizeof(f));
    RcStateMsg rs{1, 11, 300, 4242, 3};
    emit("RcState", &rs, sizeof(rs));
    LogInfo li{3, 1440388, 0xDEADBEEF, 13, 388, 240, 0, 6000, 1000, 121000};
    emit("LogInfo", &li, sizeof(li));
    LogDone ld{3, 65536, 65536, 0};
    emit("LogDone", &ld, sizeof(ld));
    OtaBegin ob{}; ob.size = 1399125; for (int i = 0; i < 32; ++i) ob.sha256[i] = static_cast<uint8_t>(i);
    emit("OtaBegin", &ob, sizeof(ob));
    OtaAck oa{8192, 3, 0, 0};
    emit("OtaAck", &oa, sizeof(oa));
    OtaResult orr{}; orr.code = 0; copyText(orr.reason, sizeof(orr.reason), "verified; rebooting");
    emit("OtaResult", &orr, sizeof(orr));
    const uint8_t payload[] = {0x00, 0x11, 0x00, 0x22};
    uint8_t wire[MAX_PACKET_WIRE];
    const size_t n = encodePacket(CHAN_LINK, payload, sizeof(payload), wire, sizeof(wire));
    emit("packet_link_00110022", wire, n);
    uint8_t mac[32];
    const char* token = "test-token";
    uint8_t msg[64];
    const size_t ctx = strlen(AUTH_CONTEXT);
    memcpy(msg, AUTH_CONTEXT, ctx);
    memcpy(msg + ctx, r.nonce, NONCE_SIZE);
    hmacSha256(reinterpret_cast<const uint8_t*>(token), strlen(token), msg, ctx + NONCE_SIZE, mac);
    emit("auth_hmac_test-token_nonceA0", mac, 32, true);
    printf("}\n");
}

int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "--vectors") == 0) { printVectors(); return 0; }
    testChecksums();
    testCobs();
    testPackets();
    testFrames();
    printf("hoplink native tests passed\n");
    return 0;
}
