#pragma once
// Hopscotch link protocol v1 — shared by the robot (ESP32-S3 BLE peripheral),
// the M5Stack Core2 bridge (BLE central + USB serial) and native host tests.
// Header-only, no Arduino dependencies. Specification: docs/LINK_PROTOCOL.md.
// The Python mirror is hoptools/link/protocol.py; tests/test_hoplink_* keep
// both byte-for-byte compatible. All multi-byte fields are little-endian.
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace hoplink {

constexpr uint16_t PROTOCOL_VERSION = 1;

// ---------------------------------------------------------------------------
// BLE GATT transport: one link frame per write / notification.
// ---------------------------------------------------------------------------
constexpr const char* DEVICE_NAME  = "Hopscotch";
constexpr const char* SERVICE_UUID = "a8f30000-5c1e-4b8e-9f2d-6b1f0d3c4a00";
constexpr const char* RX_UUID      = "a8f30001-5c1e-4b8e-9f2d-6b1f0d3c4a00"; // central -> robot (write w/o response)
constexpr const char* TX_UUID      = "a8f30002-5c1e-4b8e-9f2d-6b1f0d3c4a00"; // robot -> central (notify)
constexpr uint16_t PREFERRED_MTU = 247;
constexpr size_t FRAME_HEADER = 2;                     // type, seq
constexpr size_t MAX_FRAME = 244;                      // ATT payload at MTU 247
constexpr size_t MAX_PAYLOAD = MAX_FRAME - FRAME_HEADER;
constexpr size_t CHUNK_HEADER = 4;                     // u32 offset in LogData / OtaData
constexpr size_t MAX_CHUNK = MAX_PAYLOAD - CHUNK_HEADER; // 238

// ---------------------------------------------------------------------------
// USB serial transport (host <-> bridge): COBS(chan + body + crc16_le) + 0x00
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr uint8_t CHAN_LINK = 0x00;   // body is a link frame to/from the robot
constexpr uint8_t CHAN_BRIDGE = 0x01; // body is a UTF-8 JSON object for/from the bridge
constexpr size_t MAX_PACKET_RAW = 1 + MAX_FRAME + 2;
constexpr size_t MAX_PACKET_COBS = MAX_PACKET_RAW + MAX_PACKET_RAW / 254 + 2;
constexpr size_t MAX_PACKET_WIRE = MAX_PACKET_COBS + 1;   // buffer size for encodePacket()
constexpr size_t MAX_BRIDGE_JSON = 240;

constexpr const char* AUTH_CONTEXT = "hoplink-auth-v1"; // HMAC-SHA256(token, context || nonce)
constexpr size_t NONCE_SIZE = 16;
constexpr size_t HMAC_SIZE = 32;

// Robot-side policy constants shared with host tooling.
constexpr uint32_t RC_FRAME_TIMEOUT_MS = 300;   // virtual RC older than this = link down (failsafe)
constexpr uint32_t RC_REVOKE_MS = 1000;         // stale this long (or disconnect) = control revoked
constexpr uint32_t RC_FRAME_PERIOD_MS = 20;     // host sends 50 Hz
constexpr uint8_t MAX_STATUS_HZ = 20;
constexpr uint32_t OTA_IDLE_TIMEOUT_MS = 15000;
constexpr uint32_t OTA_ACK_INTERVAL = 4096;      // robot acks at least every 4 KiB written
constexpr uint32_t OTA_MAX_WINDOW = 8192;        // host keeps at most this many bytes unacknowledged
constexpr uint32_t LOG_MAX_READ = 65536;         // largest single LogRead request
constexpr uint16_t CRSF_MIN = 172, CRSF_MID = 992, CRSF_MAX = 1811;

enum class Type : uint8_t {
    // host -> robot
    Hello = 0x01, Auth = 0x02, Ping = 0x03,
    StatusReq = 0x10, StreamCfg = 0x11,
    RcTake = 0x20, RcRelease = 0x21, RcFrame = 0x22, Disarm = 0x23, Marker = 0x24, Note = 0x25,
    LogInfoReq = 0x30, LogRead = 0x31, LogRelease = 0x32,
    OtaBegin = 0x40, OtaData = 0x41, OtaEnd = 0x42, OtaAbort = 0x43,
    // robot -> host
    HelloRsp = 0x81, Pong = 0x83, Result = 0x84,
    Status = 0x90, LiveSample = 0x91, RunEvent = 0x92,
    RcState = 0xA0,
    LogInfo = 0xB0, LogData = 0xB1, LogDone = 0xB2,
    OtaAck = 0xC0, OtaResult = 0xC1,
    Text = 0xF0,
};

enum class Code : uint8_t {
    Ok = 0, Malformed = 1, Unauthorized = 2, Busy = 3, NotAllowed = 4, NoData = 5,
    BadArgument = 6, Failed = 7, Unsupported = 8, Timeout = 9, VersionMismatch = 10,
};

enum Capability : uint16_t {
    CAP_STATUS = 1, CAP_LIVE_SAMPLES = 2, CAP_RC_CONTROL = 4, CAP_LOG_DOWNLOAD = 8,
    CAP_OTA = 16, CAP_WIFI = 32, CAP_BOOT_HEALTH = 64,
    CAP_POSTURE = 128,   // GX12 scheme: CH9 master arm, CH10 stand/lay intent, CH3 macro buttons
};

enum StatusFlag : uint16_t {
    ST_DRIVE_ARMED = 1u << 0, ST_ARM_ARMED = 1u << 1, ST_ARMING = 1u << 2,
    ST_RC_LINK_UP = 1u << 3,      // the ACTIVE control source is fresh
    ST_BALANCE_ACTIVE = 1u << 4, ST_SAVING_LOG = 1u << 5, ST_REARM_REQUIRED = 1u << 6,
    ST_MAINTENANCE = 1u << 7, ST_MAINTENANCE_ALLOWED = 1u << 8, ST_CALIBRATION = 1u << 9,
    ST_TEST_MODE = 1u << 10, ST_SIMULATION = 1u << 11, ST_RADIO_LINK_UP = 1u << 12,
    ST_WIFI_CONNECTED = 1u << 13, ST_AUTHENTICATED = 1u << 14, ST_LOG_AVAILABLE = 1u << 15,
};

enum class RcSource : uint8_t { Radio = 0, Link = 1 };

// Status.boot_health (src/boot_health.h states, +1; 0 = not reported).
enum BootHealthCode : uint8_t {
    BOOT_UNKNOWN = 0, BOOT_VALID = 1, BOOT_PENDING_VERIFY = 2, BOOT_MARKED_VALID = 3,
    BOOT_ROLLING_BACK = 4, BOOT_ROLLBACK_FAILED = 5,
};

enum class RcReason : uint8_t {
    None = 0, Granted = 1, Released = 2,
    DeniedArmed = 3, DeniedUnauthorized = 4, DeniedNoFrame = 5, DeniedSwitchesHigh = 6,
    DeniedRadioArmed = 7, DeniedBusy = 8,
    RevokedTimeout = 9, RevokedDisconnect = 10, RevokedRadioOverride = 11, RevokedDisarm = 12,
};

enum class RunEventKind : uint8_t { Started = 1, Ended = 2, Marker = 3, LogSaved = 4 };

// Channel-map slots reported in HelloRsp.channel_map (0-based CRSF channels).
enum ChannelSlot : uint8_t {
    SLOT_STEERING = 0, SLOT_THROTTLE, SLOT_DRIVE_ARM, SLOT_ARMS_ARM, SLOT_EXECUTE,
    SLOT_ARM_MOVE_MARKER, SLOT_BALANCE_SELECT, SLOT_ARM_SPEED, SLOT_ARM_NUDGE,
    SLOT_FAST_SELECT, SLOT_STANDING_THROTTLE, SLOT_STANDING_STEERING, CHANNEL_SLOTS
};

#pragma pack(push, 1)
struct Hello { uint16_t protocol_version; uint8_t client_kind; uint8_t reserved; char client_name[16]; };
struct HelloRsp {
    uint16_t protocol_version, telemetry_schema, sample_size, capabilities;
    uint8_t nonce[NONCE_SIZE];
    char firmware[16], git_sha[16], build[20], slot[8];
    uint32_t uptime_ms;
    uint8_t channel_map[CHANNEL_SLOTS];
    uint16_t mtu;
    uint8_t authenticated, rc_source;
};
struct Auth { uint8_t hmac[HMAC_SIZE]; };
struct Ping { uint32_t host_ms, token; };
struct Pong { uint32_t host_ms, token, robot_ms; };
struct ResultMsg { uint8_t for_type, for_seq, code; char text[40]; };
struct StreamCfg { uint8_t status_hz, live_samples; uint16_t reserved; };
struct MotorStatus {
    uint8_t id, flags; // flags: 1 online, 2 enabled
    uint16_t error, age_ms;
    int16_t temp_c10;
    float pos, vel, torque;
};
struct Status {
    uint32_t uptime_ms, snapshot_seq;
    uint16_t flags;
    uint8_t rc_source, balance_state;
    int8_t rssi;
    uint8_t lq;
    uint16_t rc_age_ms;
    float tilt, rate, setpoint, voltage, current;
    uint16_t inner_fault, log_samples;
    uint32_t balance_max_us, control_max_us, free_heap;
    MotorStatus motors[6];
    uint16_t channels[16];
    char state_name[12];
    char end_reason[24];
    uint8_t boot_health;   // BootHealthCode; appended in v1 (older robots send 240 bytes)
    uint8_t posture;       // bits 0-4 posture state, 5-7 active macro; appended (older robots: 241 bytes)
};
struct LiveSampleHeader { uint16_t sample_index; }; // followed by one raw BalanceSample (240 bytes)
struct RunEventMsg { uint8_t kind, reserved; uint16_t marker; uint32_t run_id, uptime_ms; char text[48]; };
struct RcFrame { uint16_t channels[16]; uint8_t counter, flags; };
struct RcStateMsg { uint8_t source, reason; uint16_t frame_age_ms; uint32_t frames_received, frames_rejected; };
struct Note { char text[64]; };
struct LogInfo {
    uint32_t snapshot_id, size, crc32;
    uint16_t schema, header_size, sample_size, reserved;
    uint32_t sample_count, start_uptime_ms, end_uptime_ms;
};
struct LogRead { uint32_t snapshot_id, offset, length; };
struct LogDone { uint32_t snapshot_id, offset, length; uint8_t code; };
struct OtaBegin { uint32_t size; uint8_t sha256[32]; };
struct OtaAck { uint32_t next_offset; uint8_t code, reserved; uint16_t reserved2; };
struct OtaResult { uint8_t code; char reason[31]; };
#pragma pack(pop)

static_assert(sizeof(Hello) == 20, "Hello layout");
static_assert(sizeof(HelloRsp) == 104, "HelloRsp layout");
static_assert(sizeof(ResultMsg) == 43, "Result layout");
static_assert(sizeof(MotorStatus) == 20, "MotorStatus layout");
static_assert(sizeof(Status) == 242, "Status layout");
static_assert(sizeof(Status) <= MAX_PAYLOAD, "Status must fit one frame");
static_assert(sizeof(RunEventMsg) == 60, "RunEvent layout");
static_assert(sizeof(RcFrame) == 34, "RcFrame layout");
static_assert(sizeof(RcStateMsg) == 12, "RcState layout");
static_assert(sizeof(LogInfo) == 32, "LogInfo layout");
static_assert(sizeof(LogDone) == 13, "LogDone layout");
static_assert(sizeof(OtaBegin) == 36, "OtaBegin layout");
static_assert(sizeof(OtaAck) == 8, "OtaAck layout");
static_assert(sizeof(OtaResult) == 32, "OtaResult layout");
static_assert(sizeof(LiveSampleHeader) + 240 == MAX_PAYLOAD, "LiveSample must fill one frame");

// ---------------------------------------------------------------------------
// Frame helpers
// ---------------------------------------------------------------------------
// Writes [type][seq][payload]. Returns total length, or 0 if it cannot fit.
inline size_t buildFrame(uint8_t* out, size_t cap, Type type, uint8_t seq, const void* payload, size_t len) {
    if (len > MAX_PAYLOAD || cap < FRAME_HEADER + len) return 0;
    out[0] = static_cast<uint8_t>(type);
    out[1] = seq;
    if (len) memcpy(out + FRAME_HEADER, payload, len);
    return FRAME_HEADER + len;
}

// Copies a fixed-size payload; shorter payloads are zero-extended so later
// protocol revisions may append fields. Returns false if the frame is longer
// than the struct allows for a fixed message or shorter than `min_len`.
template <typename T>
inline bool readPayload(const uint8_t* payload, size_t len, T& out, size_t min_len = sizeof(T)) {
    if (len < min_len) return false;
    memset(&out, 0, sizeof(T));
    memcpy(&out, payload, len < sizeof(T) ? len : sizeof(T));
    return true;
}

inline void copyText(char* dst, size_t cap, const char* src) {
    if (!cap) return;
    size_t i = 0;
    for (; src && src[i] && i + 1 < cap; ++i) dst[i] = src[i];
    for (; i < cap; ++i) dst[i] = '\0';
}

inline bool validChannel(uint16_t v) { return v >= CRSF_MIN && v <= CRSF_MAX; }

// ---------------------------------------------------------------------------
// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): "123456789" -> 0x29B1
// ---------------------------------------------------------------------------
inline uint16_t crc16(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

// CRC-32/IEEE (zlib.crc32): "123456789" -> 0xCBF43926. Pass the previous
// return value to continue a running checksum.
inline uint32_t crc32(const uint8_t* data, size_t len, uint32_t previous = 0) {
    uint32_t crc = ~previous;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

// ---------------------------------------------------------------------------
// COBS (consistent overhead byte stuffing). Encoded output has no zero bytes.
// ---------------------------------------------------------------------------
// Canonical encoding (no trailing code byte after a final full 254-byte
// block). `cap` must be at least len + len / 254 + 2.
inline size_t cobsEncode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
    if (cap < len + len / 254 + 2) return 0;
    size_t write = 1, code_pos = 0;
    uint8_t code = 1;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t b = in[i];
        if (b) { out[write++] = b; ++code; }
        if (!b || code == 0xFF) {
            out[code_pos] = code; code = 1; code_pos = write;
            if (!b || i + 1 < len) ++write;
        }
    }
    out[code_pos] = code;
    return write;
}

// Returns decoded length, or -1 for malformed input / insufficient space.
inline long cobsDecode(const uint8_t* in, size_t len, uint8_t* out, size_t cap) {
    size_t read = 0, write = 0;
    while (read < len) {
        const uint8_t code = in[read++];
        if (code == 0) return -1;
        for (uint8_t i = 1; i < code; ++i) {
            if (read >= len || write >= cap || in[read] == 0) return -1;
            out[write++] = in[read++];
        }
        if (code != 0xFF && read < len) {
            if (write >= cap) return -1;
            out[write++] = 0;
        }
    }
    return static_cast<long>(write);
}

// Encodes one serial packet (COBS + trailing 0x00). Returns bytes written or 0.
inline size_t encodePacket(uint8_t chan, const uint8_t* body, size_t len, uint8_t* out, size_t cap) {
    if (len > MAX_FRAME) return 0;
    uint8_t raw[MAX_PACKET_RAW];
    raw[0] = chan;
    if (len) memcpy(raw + 1, body, len);
    const uint16_t crc = crc16(raw, len + 1);
    raw[len + 1] = static_cast<uint8_t>(crc & 0xFF);
    raw[len + 2] = static_cast<uint8_t>(crc >> 8);
    const size_t n = cobsEncode(raw, len + 3, out, cap);
    if (!n || n >= cap) return 0;
    out[n] = 0;
    return n + 1;
}

// Incremental serial packet decoder. feed() returns true when a complete,
// CRC-valid packet is available via chan()/body()/length(). Malformed or
// oversized packets are counted and discarded at the next delimiter.
class PacketDecoder {
public:
    bool feed(uint8_t byte) {
        if (byte != 0) {
            if (_len < sizeof(_buf)) _buf[_len++] = byte;
            else _overflow = true;
            return false;
        }
        const size_t n = _len;
        const bool overflow = _overflow;
        _len = 0; _overflow = false;
        if (n == 0) return false;               // idle delimiters are allowed
        if (overflow) { ++_errors; return false; }
        const long raw = cobsDecode(_buf, n, _raw, sizeof(_raw));
        if (raw < 3) { ++_errors; return false; }
        const uint16_t crc = static_cast<uint16_t>(_raw[raw - 2] | (_raw[raw - 1] << 8));
        if (crc16(_raw, static_cast<size_t>(raw - 2)) != crc) { ++_errors; return false; }
        _chan = _raw[0];
        _body_len = static_cast<size_t>(raw - 3);
        return true;
    }
    uint8_t chan() const { return _chan; }
    const uint8_t* body() const { return _raw + 1; }
    size_t length() const { return _body_len; }
    uint32_t errors() const { return _errors; }
private:
    uint8_t _buf[MAX_PACKET_COBS + 8];
    uint8_t _raw[MAX_PACKET_COBS + 8];
    size_t _len = 0, _body_len = 0;
    bool _overflow = false;
    uint8_t _chan = 0;
    uint32_t _errors = 0;
};

}  // namespace hoplink
