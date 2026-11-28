#pragma once
// Robot side of the Hopscotch link protocol: authentication, status and live
// telemetry streaming, virtual-RC forwarding, saved-run download and firmware
// update. Portable C++17 with no Arduino, FreeRTOS or BLE dependencies: the
// firmware adapts it to NimBLE in link_service.cpp, and tests/link_emulator.cpp
// runs the same code natively as a virtual robot for host-tool tests.
//
// Threading: every method must be called from one task (the link task).
#include <cstddef>
#include <cstdint>
#include "hoplink.h"
#include "hoplink_sha256.h"

namespace hoplink_robot {

class LinkTransport {
public:
    virtual ~LinkTransport() = default;
    // Sends one link frame. Returns false when the radio has no buffer space;
    // the session retries later (bulk) or keeps it queued (replies).
    virtual bool send(const uint8_t* frame, size_t len) = 0;
    virtual uint16_t mtu() const = 0;
    virtual void disconnect() = 0;
};

class LinkRobot {
public:
    virtual ~LinkRobot() = default;
    virtual uint32_t nowMs() = 0;
    virtual void randomBytes(uint8_t* out, size_t len) = 0;
    virtual const char* token() = 0;                       // HOPSCOTCH_API_TOKEN
    // Fills identity fields of HelloRsp (versions, firmware, build, slot,
    // capabilities, channel map, uptime). The session sets nonce/mtu/auth.
    virtual void identity(hoplink::HelloRsp& rsp) = 0;
    virtual bool status(hoplink::Status& out) = 0;          // latest snapshot
    // Requests serviced asynchronously by the control owner.
    virtual void disarm() = 0;
    virtual hoplink::Code marker() = 0;
    virtual hoplink::Code note(const char* text) = 0;
    virtual void rcFrame(const uint16_t channels[16]) = 0;
    virtual void rcReject() = 0;
    virtual void rcTake() = 0;
    virtual void rcRelease() = 0;
    virtual void sessionChanged(bool connected, bool authenticated) = 0;
    // Returns true (and fills `out`) when arbitration state changed since `version`.
    virtual bool rcState(uint32_t& version, hoplink::RcStateMsg& out) = 0;
    // Live samples: peek, then pop only after a successful send.
    virtual bool peekLiveSample(uint16_t& index, uint8_t sample[240]) = 0;
    virtual void popLiveSample() = 0;
    virtual bool nextRunEvent(hoplink::RunEventMsg& out) = 0;
    // Saved run: copy the raw BAL2 file under the disarmed interlock. The
    // pointer stays valid until releaseLog().
    virtual hoplink::Code snapshotLog(const uint8_t*& data, size_t& size) = 0;
    virtual void releaseLog() = 0;
    // Firmware update into the inactive slot.
    virtual hoplink::Code otaBegin(uint32_t size, char* reason, size_t reason_len) = 0;
    virtual bool otaWrite(const uint8_t* data, size_t len) = 0;
    virtual hoplink::Code otaEnd(char* reason, size_t reason_len) = 0; // success schedules reboot
    virtual void otaAbort(const char* why) = 0;
};

struct LinkStats {
    uint32_t rx_frames = 0, tx_frames = 0, tx_busy = 0, malformed = 0, unauthorized = 0;
    uint32_t auth_failures = 0, rc_frames = 0, rc_rejected = 0, reply_drops = 0;
    uint32_t live_sent = 0, status_sent = 0, log_bytes = 0, ota_bytes = 0;
};

class LinkSession {
public:
    LinkSession(LinkRobot& robot, LinkTransport& transport) : _robot(robot), _tx(transport) {}
    void onConnect();
    void onDisconnect();
    void onFrame(const uint8_t* data, size_t len);
    void poll();                       // call every few milliseconds
    bool connected() const { return _connected; }
    bool authenticated() const { return _authenticated; }
    bool otaActive() const { return _ota_active; }
    uint32_t otaReceived() const { return _ota_received; }
    uint32_t otaSize() const { return _ota_size; }
    const LinkStats& stats() const { return _stats; }

private:
    struct Pending { uint8_t type; uint8_t len; uint8_t payload[hoplink::MAX_PAYLOAD]; };
    static constexpr int REPLY_SLOTS = 12;

    bool transmit(hoplink::Type type, const void* payload, size_t len);
    void reply(hoplink::Type type, const void* payload, size_t len);
    void result(uint8_t for_type, uint8_t for_seq, hoplink::Code code, const char* text = "");
    void drainReplies();
    void handle(hoplink::Type type, uint8_t seq, const uint8_t* p, size_t len);
    void handleOtaData(const uint8_t* p, size_t len);
    void otaAck(uint32_t next, hoplink::Code code);
    void endOta(hoplink::Code code, const char* reason, bool notify);
    void resetLog(bool release);
    void streamLog();

    LinkRobot& _robot;
    LinkTransport& _tx;
    LinkStats _stats;
    Pending _replies[REPLY_SLOTS];
    int _reply_head = 0, _reply_count = 0;
    uint8_t _tx_seq = 0;
    bool _connected = false, _authenticated = false, _nonce_valid = false;
    uint8_t _nonce[hoplink::NONCE_SIZE] = {};
    uint8_t _auth_failures = 0;
    uint8_t _status_hz = 0;
    bool _live = false;
    uint32_t _last_status_ms = 0;
    uint32_t _rc_version = 0;
    // Saved-run download
    const uint8_t* _log = nullptr;
    size_t _log_size = 0;
    uint32_t _log_crc = 0, _log_snapshot = 0;
    bool _log_streaming = false;
    uint32_t _log_offset = 0, _log_end = 0, _log_req_offset = 0;
    // Firmware update
    bool _ota_active = false, _ota_stale_reported = false;
    uint32_t _ota_size = 0, _ota_received = 0, _ota_last_ack = 0, _ota_gap_reported = UINT32_MAX;
    uint32_t _ota_dup_acked = UINT32_MAX;
    uint32_t _ota_activity_ms = 0;
    uint8_t _ota_sha[32] = {};
    hoplink::Sha256 _sha;
};

}  // namespace hoplink_robot
