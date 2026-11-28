#include "link_session.h"
#include <cstdio>
#include <cstring>

namespace hoplink_robot {

using hoplink::Code;
using hoplink::Type;

namespace {
uint32_t rd32(const uint8_t* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }
uint16_t rd16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }
// Requests an unauthenticated peer may make (stopping is always permitted).
bool openRequest(Type t) {
    return t == Type::Hello || t == Type::Auth || t == Type::Ping || t == Type::StatusReq || t == Type::Disarm;
}
}  // namespace

void LinkSession::onConnect() {
    _connected = true;
    _authenticated = false;
    _nonce_valid = false;
    _auth_failures = 0;
    _status_hz = 0;
    _live = false;
    _reply_count = 0;
    _robot.sessionChanged(true, false);
}

void LinkSession::onDisconnect() {
    if (_ota_active) endOta(Code::Failed, "link disconnected", false);
    resetLog(true);
    _connected = false;
    _authenticated = false;
    _nonce_valid = false;
    _status_hz = 0;
    _live = false;
    _reply_count = 0;
    _robot.sessionChanged(false, false);
}

bool LinkSession::transmit(Type type, const void* payload, size_t len) {
    uint8_t frame[hoplink::MAX_FRAME];
    const size_t n = hoplink::buildFrame(frame, sizeof(frame), type, _tx_seq, payload, len);
    if (!n) return true;  // cannot happen for protocol structs; never retry forever
    if (!_tx.send(frame, n)) { ++_stats.tx_busy; return false; }
    ++_tx_seq;
    ++_stats.tx_frames;
    return true;
}

void LinkSession::reply(Type type, const void* payload, size_t len) {
    if (!_connected) return;
    if (_reply_count == 0 && transmit(type, payload, len)) return;
    if (_reply_count >= REPLY_SLOTS || len > hoplink::MAX_PAYLOAD) { ++_stats.reply_drops; return; }
    Pending& p = _replies[(_reply_head + _reply_count) % REPLY_SLOTS];
    p.type = static_cast<uint8_t>(type);
    p.len = static_cast<uint8_t>(len);
    if (len) memcpy(p.payload, payload, len);
    ++_reply_count;
}

void LinkSession::drainReplies() {
    while (_reply_count) {
        const Pending& p = _replies[_reply_head];
        if (!transmit(static_cast<Type>(p.type), p.payload, p.len)) return;
        _reply_head = (_reply_head + 1) % REPLY_SLOTS;
        --_reply_count;
    }
}

void LinkSession::result(uint8_t for_type, uint8_t for_seq, Code code, const char* text) {
    hoplink::ResultMsg r{};
    r.for_type = for_type; r.for_seq = for_seq; r.code = static_cast<uint8_t>(code);
    hoplink::copyText(r.text, sizeof(r.text), text);
    reply(Type::Result, &r, sizeof(r));
}

void LinkSession::onFrame(const uint8_t* data, size_t len) {
    if (!_connected) return;
    if (len < hoplink::FRAME_HEADER || len > hoplink::MAX_FRAME) { ++_stats.malformed; return; }
    ++_stats.rx_frames;
    const Type type = static_cast<Type>(data[0]);
    const uint8_t seq = data[1];
    if (!_authenticated && !openRequest(type)) {
        ++_stats.unauthorized;
        if (type == Type::RcFrame) { ++_stats.rc_rejected; return; }  // high rate: no reply flood
        if (type == Type::RcTake) {
            hoplink::RcStateMsg s{};
            s.source = static_cast<uint8_t>(hoplink::RcSource::Radio);
            s.reason = static_cast<uint8_t>(hoplink::RcReason::DeniedUnauthorized);
            reply(Type::RcState, &s, sizeof(s));
            return;
        }
        result(data[0], seq, Code::Unauthorized, "authenticate first");
        return;
    }
    handle(type, seq, data + hoplink::FRAME_HEADER, len - hoplink::FRAME_HEADER);
}

void LinkSession::handle(Type type, uint8_t seq, const uint8_t* p, size_t len) {
    const uint8_t t = static_cast<uint8_t>(type);
    switch (type) {
    case Type::Hello: {
        // Hello starts a new session: a different host process (or a restart)
        // must authenticate again and request its own streams. RC control
        // is unaffected here; the old host's missing frames revoke it.
        if (_authenticated) _robot.sessionChanged(true, false);
        _authenticated = false;
        _status_hz = 0;
        _live = false;
        hoplink::HelloRsp rsp{};
        _robot.identity(rsp);
        rsp.protocol_version = hoplink::PROTOCOL_VERSION;
        _robot.randomBytes(_nonce, sizeof(_nonce));
        _nonce_valid = true;
        memcpy(rsp.nonce, _nonce, sizeof(_nonce));
        rsp.mtu = _tx.mtu();
        rsp.authenticated = _authenticated ? 1 : 0;
        reply(Type::HelloRsp, &rsp, sizeof(rsp));
        return;
    }
    case Type::Auth: {
        hoplink::Auth a;
        if (!hoplink::readPayload(p, len, a)) { ++_stats.malformed; result(t, seq, Code::Malformed); return; }
        if (!_nonce_valid) { result(t, seq, Code::NotAllowed, "send Hello first"); return; }
        uint8_t msg[32 + hoplink::NONCE_SIZE];
        const size_t ctx = strlen(hoplink::AUTH_CONTEXT);
        memcpy(msg, hoplink::AUTH_CONTEXT, ctx);
        memcpy(msg + ctx, _nonce, sizeof(_nonce));
        const char* key = _robot.token();
        uint8_t expected[32];
        hoplink::hmacSha256(reinterpret_cast<const uint8_t*>(key), strlen(key), msg, ctx + sizeof(_nonce), expected);
        if (hoplink::equalDigest(expected, a.hmac, sizeof(expected))) {
            _authenticated = true;
            _auth_failures = 0;
            _robot.sessionChanged(true, true);
            result(t, seq, Code::Ok, "authenticated");
        } else {
            ++_stats.auth_failures;
            result(t, seq, Code::Unauthorized, "bad token");
            if (++_auth_failures >= 5) { drainReplies(); _tx.disconnect(); }
        }
        return;
    }
    case Type::Ping: {
        hoplink::Ping ping;
        if (!hoplink::readPayload(p, len, ping)) { result(t, seq, Code::Malformed); return; }
        hoplink::Pong pong{ping.host_ms, ping.token, _robot.nowMs()};
        reply(Type::Pong, &pong, sizeof(pong));
        return;
    }
    case Type::StatusReq: {
        hoplink::Status s{};
        if (!_robot.status(s)) { result(t, seq, Code::NoData, "no snapshot yet"); return; }
        if (_authenticated) s.flags |= hoplink::ST_AUTHENTICATED;
        reply(Type::Status, &s, sizeof(s));
        return;
    }
    case Type::StreamCfg: {
        hoplink::StreamCfg c;
        if (!hoplink::readPayload(p, len, c, 2)) { result(t, seq, Code::Malformed); return; }
        _status_hz = c.status_hz > hoplink::MAX_STATUS_HZ ? hoplink::MAX_STATUS_HZ : c.status_hz;
        _live = c.live_samples != 0;
        if (_live && _tx.mtu() < hoplink::PREFERRED_MTU) {
            _live = false;
            result(t, seq, Code::Unsupported, "live samples need MTU 247");
            return;
        }
        result(t, seq, Code::Ok);
        return;
    }
    case Type::RcTake: _robot.rcTake(); return;        // RcState follows from the control owner
    case Type::RcRelease: _robot.rcRelease(); return;
    case Type::RcFrame: {
        if (len < 32) { ++_stats.rc_rejected; _robot.rcReject(); return; }
        uint16_t ch[16];
        bool ok = true;
        for (int i = 0; i < 16; ++i) { ch[i] = rd16(p + 2 * i); ok &= hoplink::validChannel(ch[i]); }
        if (!ok) { ++_stats.rc_rejected; _robot.rcReject(); return; }
        ++_stats.rc_frames;
        _robot.rcFrame(ch);
        return;
    }
    case Type::Disarm:
        _robot.disarm();
        result(t, seq, Code::Ok, "disarm requested");
        return;
    case Type::Marker:
        result(t, seq, _robot.marker());
        return;
    case Type::Note: {
        char text[65] = {};
        memcpy(text, p, len < 64 ? len : 64);
        result(t, seq, _robot.note(text));
        return;
    }
    case Type::LogInfoReq: {
        if (_ota_active) { result(t, seq, Code::Busy, "update in progress"); return; }
        resetLog(true);
        const uint8_t* data = nullptr;
        size_t size = 0;
        const Code code = _robot.snapshotLog(data, size);
        if (code != Code::Ok || !data || size < 28) {
            if (code == Code::Ok) _robot.releaseLog();
            result(t, seq, code == Code::Ok ? Code::NoData : code, "no saved run available");
            return;
        }
        _log = data; _log_size = size;
        _log_crc = hoplink::crc32(data, size);
        ++_log_snapshot;
        hoplink::LogInfo info{};
        info.snapshot_id = _log_snapshot;
        info.size = static_cast<uint32_t>(size);
        info.crc32 = _log_crc;
        info.schema = rd16(data + 4);
        info.header_size = rd16(data + 6);
        info.sample_size = rd16(data + 8);
        info.sample_count = rd32(data + 12);
        info.start_uptime_ms = rd32(data + 16);
        info.end_uptime_ms = rd32(data + 20);
        reply(Type::LogInfo, &info, sizeof(info));
        return;
    }
    case Type::LogRead: {
        hoplink::LogRead r;
        if (!hoplink::readPayload(p, len, r)) { result(t, seq, Code::Malformed); return; }
        if (!_log || r.snapshot_id != _log_snapshot) { result(t, seq, Code::NoData, "request LogInfo first"); return; }
        if (r.offset > _log_size || r.length == 0 || r.length > hoplink::LOG_MAX_READ) { result(t, seq, Code::BadArgument); return; }
        _log_req_offset = _log_offset = r.offset;
        _log_end = r.offset + r.length > _log_size ? static_cast<uint32_t>(_log_size) : r.offset + r.length;
        _log_streaming = true;
        streamLog();
        return;
    }
    case Type::LogRelease:
        resetLog(true);
        result(t, seq, Code::Ok);
        return;
    case Type::OtaBegin: {
        hoplink::OtaBegin b;
        if (!hoplink::readPayload(p, len, b)) { result(t, seq, Code::Malformed); return; }
        if (_ota_active) { result(t, seq, Code::Busy, "update already active"); return; }
        resetLog(true);
        char reason[40] = "";
        const Code code = _robot.otaBegin(b.size, reason, sizeof(reason));
        if (code != Code::Ok) { result(t, seq, code, reason[0] ? reason : "cannot begin update"); return; }
        _ota_active = true;
        _ota_size = b.size;
        _ota_received = _ota_last_ack = 0;
        _ota_gap_reported = UINT32_MAX;
        _ota_stale_reported = false;
        _ota_dup_acked = UINT32_MAX;
        _ota_activity_ms = _robot.nowMs();
        memcpy(_ota_sha, b.sha256, sizeof(_ota_sha));
        _sha.reset();
        otaAck(0, Code::Ok);
        return;
    }
    case Type::OtaData:
        handleOtaData(p, len);
        return;
    case Type::OtaEnd: {
        if (!_ota_active) { result(t, seq, Code::NotAllowed, "no update active"); return; }
        if (_ota_received != _ota_size) { endOta(Code::BadArgument, "size mismatch", true); return; }
        uint8_t digest[32];
        _sha.finish(digest);
        if (memcmp(digest, _ota_sha, sizeof(digest)) != 0) { endOta(Code::Failed, "sha256 mismatch", true); return; }
        char reason[32] = "";
        const Code code = _robot.otaEnd(reason, sizeof(reason));
        _ota_active = false;
        hoplink::OtaResult res{};
        res.code = static_cast<uint8_t>(code);
        hoplink::copyText(res.reason, sizeof(res.reason), reason[0] ? reason : (code == Code::Ok ? "verified; rebooting" : "verification failed"));
        if (code != Code::Ok) _robot.otaAbort(res.reason);
        reply(Type::OtaResult, &res, sizeof(res));
        return;
    }
    case Type::OtaAbort:
        if (_ota_active) endOta(Code::Failed, "host abort", false);
        result(t, seq, Code::Ok);
        return;
    default:
        result(t, seq, Code::Unsupported, "unknown message type");
        return;
    }
}

void LinkSession::otaAck(uint32_t next, Code code) {
    hoplink::OtaAck a{};
    a.next_offset = next;
    a.code = static_cast<uint8_t>(code);
    reply(Type::OtaAck, &a, sizeof(a));
}

void LinkSession::handleOtaData(const uint8_t* p, size_t len) {
    if (!_ota_active) {
        // Report once; a host streaming after an abort must not flood replies.
        if (!_ota_stale_reported) result(static_cast<uint8_t>(Type::OtaData), 0, Code::NotAllowed, "no update active");
        _ota_stale_reported = true;
        return;
    }
    if (len < hoplink::CHUNK_HEADER) { ++_stats.malformed; return; }
    const uint32_t offset = rd32(p);
    const uint8_t* data = p + hoplink::CHUNK_HEADER;
    const size_t n = len - hoplink::CHUNK_HEADER;
    _ota_activity_ms = _robot.nowMs();
    if (offset < _ota_received) {
        // Duplicate (resend after a lost ack): report the position once so a
        // host that lost the final OtaAck can resynchronize.
        if (_ota_dup_acked != _ota_received) { _ota_dup_acked = _ota_received; otaAck(_ota_received, Code::Ok); }
        return;
    }
    if (offset > _ota_received) {                 // gap: ask once per position
        if (_ota_gap_reported != _ota_received) {
            _ota_gap_reported = _ota_received;
            otaAck(_ota_received, Code::Busy);
        }
        return;
    }
    if (n == 0) return;
    if (n > _ota_size - _ota_received) { endOta(Code::BadArgument, "data beyond image size", true); return; }
    if (!_robot.otaWrite(data, n)) { endOta(Code::Failed, "flash write failed", true); return; }
    _sha.update(data, n);
    _ota_received += static_cast<uint32_t>(n);
    _stats.ota_bytes += static_cast<uint32_t>(n);
    _ota_gap_reported = UINT32_MAX;
    if (_ota_received - _ota_last_ack >= hoplink::OTA_ACK_INTERVAL || _ota_received == _ota_size) {
        _ota_last_ack = _ota_received;
        otaAck(_ota_received, Code::Ok);
    }
}

void LinkSession::endOta(Code code, const char* reason, bool notify) {
    _ota_active = false;
    _robot.otaAbort(reason);
    if (notify) {
        hoplink::OtaResult res{};
        res.code = static_cast<uint8_t>(code);
        hoplink::copyText(res.reason, sizeof(res.reason), reason);
        reply(Type::OtaResult, &res, sizeof(res));
    }
}

void LinkSession::resetLog(bool release) {
    _log_streaming = false;
    if (_log && release) _robot.releaseLog();
    if (release) { _log = nullptr; _log_size = 0; }
}

void LinkSession::streamLog() {
    if (!_log_streaming) return;
    // Bulk data yields to queued replies; stop at the first full radio buffer.
    for (int budget = 0; budget < 24 && _log_offset < _log_end && _reply_count == 0; ++budget) {
        uint8_t payload[hoplink::MAX_PAYLOAD];
        const uint32_t remaining = _log_end - _log_offset;
        const uint32_t n = remaining < hoplink::MAX_CHUNK ? remaining : static_cast<uint32_t>(hoplink::MAX_CHUNK);
        memcpy(payload, &_log_offset, 4);   // little-endian targets only (ESP32, x86, arm64)
        memcpy(payload + 4, _log + _log_offset, n);
        if (!transmit(Type::LogData, payload, 4 + n)) return;
        _log_offset += n;
        _stats.log_bytes += n;
    }
    if (_log_offset >= _log_end) {
        _log_streaming = false;
        hoplink::LogDone done{};
        done.snapshot_id = _log_snapshot;
        done.offset = _log_req_offset;
        done.length = _log_end - _log_req_offset;
        done.code = static_cast<uint8_t>(Code::Ok);
        reply(Type::LogDone, &done, sizeof(done));
    }
}

void LinkSession::poll() {
    if (!_connected) return;
    drainReplies();
    const uint32_t now = _robot.nowMs();
    if (_ota_active && now - _ota_activity_ms > hoplink::OTA_IDLE_TIMEOUT_MS)
        endOta(Code::Timeout, "idle timeout", true);

    hoplink::RcStateMsg rc;
    if (_robot.rcState(_rc_version, rc)) reply(Type::RcState, &rc, sizeof(rc));
    if (_authenticated) {
        hoplink::RunEventMsg ev;
        while (_reply_count < REPLY_SLOTS / 2 && _robot.nextRunEvent(ev)) reply(Type::RunEvent, &ev, sizeof(ev));
    }
    drainReplies();
    if (_reply_count) return;

    if (_authenticated && _status_hz && now - _last_status_ms >= 1000u / _status_hz) {
        hoplink::Status s{};
        if (_robot.status(s)) {
            s.flags |= hoplink::ST_AUTHENTICATED;
            if (transmit(Type::Status, &s, sizeof(s))) { _last_status_ms = now; ++_stats.status_sent; }
        } else {
            _last_status_ms = now;
        }
    }
    if (_authenticated && _live) {
        uint8_t payload[hoplink::MAX_PAYLOAD];
        uint16_t index = 0;
        for (int budget = 0; budget < 8 && _robot.peekLiveSample(index, payload + 2); ++budget) {
            memcpy(payload, &index, 2);
            if (!transmit(Type::LiveSample, payload, sizeof(payload))) break;
            _robot.popLiveSample();
            ++_stats.live_sent;
        }
    } else {
        uint16_t index = 0;
        uint8_t discard[240];
        while (_robot.peekLiveSample(index, discard)) _robot.popLiveSample();  // keep the queue fresh
    }
    if (!_ota_active) streamLog();
}

}  // namespace hoplink_robot
