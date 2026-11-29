"""Hopscotch link protocol v1 (Python mirror of lib/hoplink/src/hoplink.h).

Pure standard library. Byte layouts are little-endian and must match the C++
packed structs exactly; tests/test_hoplink_protocol.py cross-checks them
against vectors produced by the native C++ implementation.
Specification: docs/LINK_PROTOCOL.md.
"""
from __future__ import annotations

import enum
import hashlib
import hmac
import struct
import zlib
from dataclasses import dataclass, field, fields
from typing import Iterator

PROTOCOL_VERSION = 1

DEVICE_NAME = "Hopscotch"
SERVICE_UUID = "a8f30000-5c1e-4b8e-9f2d-6b1f0d3c4a00"
RX_UUID = "a8f30001-5c1e-4b8e-9f2d-6b1f0d3c4a00"
TX_UUID = "a8f30002-5c1e-4b8e-9f2d-6b1f0d3c4a00"
PREFERRED_MTU = 247
FRAME_HEADER = 2
MAX_FRAME = 244
MAX_PAYLOAD = MAX_FRAME - FRAME_HEADER
CHUNK_HEADER = 4
MAX_CHUNK = MAX_PAYLOAD - CHUNK_HEADER

SERIAL_BAUD = 921600
CHAN_LINK = 0x00
CHAN_BRIDGE = 0x01
MAX_BRIDGE_JSON = 240

AUTH_CONTEXT = b"hoplink-auth-v1"
NONCE_SIZE = 16
HMAC_SIZE = 32

RC_FRAME_TIMEOUT_MS = 300
RC_REVOKE_MS = 1000
RC_FRAME_PERIOD_MS = 20
MAX_STATUS_HZ = 20
OTA_IDLE_TIMEOUT_MS = 15000
OTA_ACK_INTERVAL = 4096
OTA_MAX_WINDOW = 8192
LOG_MAX_READ = 65536
CRSF_MIN, CRSF_MID, CRSF_MAX = 172, 992, 1811
SAMPLE_SIZE = 240


class Type(enum.IntEnum):
    HELLO = 0x01
    AUTH = 0x02
    PING = 0x03
    STATUS_REQ = 0x10
    STREAM_CFG = 0x11
    RC_TAKE = 0x20
    RC_RELEASE = 0x21
    RC_FRAME = 0x22
    DISARM = 0x23
    MARKER = 0x24
    NOTE = 0x25
    LOG_INFO_REQ = 0x30
    LOG_READ = 0x31
    LOG_RELEASE = 0x32
    OTA_BEGIN = 0x40
    OTA_DATA = 0x41
    OTA_END = 0x42
    OTA_ABORT = 0x43
    HELLO_RSP = 0x81
    PONG = 0x83
    RESULT = 0x84
    STATUS = 0x90
    LIVE_SAMPLE = 0x91
    RUN_EVENT = 0x92
    RC_STATE = 0xA0
    LOG_INFO = 0xB0
    LOG_DATA = 0xB1
    LOG_DONE = 0xB2
    OTA_ACK = 0xC0
    OTA_RESULT = 0xC1
    TEXT = 0xF0


class Code(enum.IntEnum):
    OK = 0
    MALFORMED = 1
    UNAUTHORIZED = 2
    BUSY = 3
    NOT_ALLOWED = 4
    NO_DATA = 5
    BAD_ARGUMENT = 6
    FAILED = 7
    UNSUPPORTED = 8
    TIMEOUT = 9
    VERSION_MISMATCH = 10


class Capability(enum.IntFlag):
    STATUS = 1
    LIVE_SAMPLES = 2
    RC_CONTROL = 4
    LOG_DOWNLOAD = 8
    OTA = 16
    WIFI = 32
    BOOT_HEALTH = 64
    POSTURE = 128   # GX12 scheme: CH9 master arm, CH10 stand/lay intent, CH3 macro buttons


class StatusFlag(enum.IntFlag):
    DRIVE_ARMED = 1 << 0
    ARM_ARMED = 1 << 1
    ARMING = 1 << 2
    RC_LINK_UP = 1 << 3
    BALANCE_ACTIVE = 1 << 4
    SAVING_LOG = 1 << 5
    REARM_REQUIRED = 1 << 6
    MAINTENANCE = 1 << 7
    MAINTENANCE_ALLOWED = 1 << 8
    CALIBRATION = 1 << 9
    TEST_MODE = 1 << 10
    SIMULATION = 1 << 11
    RADIO_LINK_UP = 1 << 12
    WIFI_CONNECTED = 1 << 13
    AUTHENTICATED = 1 << 14
    LOG_AVAILABLE = 1 << 15


class RcSource(enum.IntEnum):
    RADIO = 0
    LINK = 1


class RcReason(enum.IntEnum):
    NONE = 0
    GRANTED = 1
    RELEASED = 2
    DENIED_ARMED = 3
    DENIED_UNAUTHORIZED = 4
    DENIED_NO_FRAME = 5
    DENIED_SWITCHES_HIGH = 6
    DENIED_RADIO_ARMED = 7
    DENIED_BUSY = 8
    REVOKED_TIMEOUT = 9
    REVOKED_DISCONNECT = 10
    REVOKED_RADIO_OVERRIDE = 11
    REVOKED_DISARM = 12


class RunEventKind(enum.IntEnum):
    STARTED = 1
    ENDED = 2
    MARKER = 3
    LOG_SAVED = 4


CHANNEL_SLOTS = (
    "steering", "throttle", "drive_arm", "arms_arm", "execute", "arm_move_marker",
    "balance_select", "arm_speed", "arm_nudge", "fast_select", "standing_throttle",
    "standing_steering",
)
BALANCE_STATES = ("idle", "tipping_up", "balancing", "returning_arms", "lowering")
BOOT_HEALTH = ("unknown", "valid", "pending_verify", "marked_valid", "rolling_back", "rollback_failed")
# src/posture.h State and src/macros.h Id (stable IDs; Status.posture = state | macro << 5).
POSTURE_STATES = ("off", "arming", "ready", "standing_up", "balancing", "laying_down", "settling",
                  "self_righting", "lowering_on_arms", "flipping", "macro", "on_back", "blocked", "gave_up")
MACROS = ("none", "jump", "flip", "twirl", "wave", "wiggle", "push_ups")


# ---------------------------------------------------------------------------
# Messages. Each dataclass maps 1:1 onto a packed C++ struct via FORMAT.
# Strings are fixed-size NUL-padded byte fields; byte arrays stay bytes.
# ---------------------------------------------------------------------------
def _cstr(raw: bytes) -> str:
    return raw.split(b"\0", 1)[0].decode("utf-8", "replace")


def _pad(text: str | bytes, size: int) -> bytes:
    data = text.encode("utf-8") if isinstance(text, str) else bytes(text)
    return data[: size - 1].ljust(size, b"\0") if size else b""


class Message:
    """Base: subclasses define TYPE, FORMAT (struct, no prefix) and STRINGS."""

    TYPE: Type
    FORMAT: str = ""
    STRINGS: dict[str, int] = {}

    @classmethod
    def struct_size(cls) -> int:
        return struct.calcsize("<" + cls.FORMAT)

    def _values(self) -> list:
        out = []
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name in self.STRINGS:
                v = _pad(v, self.STRINGS[f.name])
            if isinstance(v, (list, tuple)):
                out.extend(v)
            else:
                out.append(v)
        return out

    def pack(self) -> bytes:
        return struct.pack("<" + self.FORMAT, *self._values())

    @classmethod
    def unpack(cls, payload: bytes):
        size = cls.struct_size()
        if len(payload) < size:
            payload = bytes(payload) + bytes(size - len(payload))  # zero-extend like C++
        values = list(struct.unpack_from("<" + cls.FORMAT, payload, 0))
        kwargs = {}
        for f in fields(cls):
            count = getattr(cls, "_COUNTS", {}).get(f.name, 1)
            chunk = values[:count]
            del values[:count]
            value = chunk if count > 1 else chunk[0]
            if f.name in cls.STRINGS:
                value = _cstr(value)
            kwargs[f.name] = value
        return cls(**kwargs)


@dataclass
class Hello(Message):
    protocol_version: int = PROTOCOL_VERSION
    client_kind: int = 0  # 0 host tool, 1 bridge
    reserved: int = 0
    client_name: str = "hoptools"
    TYPE = Type.HELLO
    FORMAT = "HBB16s"
    STRINGS = {"client_name": 16}


@dataclass
class HelloRsp(Message):
    protocol_version: int = 0
    telemetry_schema: int = 0
    sample_size: int = 0
    capabilities: int = 0
    nonce: bytes = bytes(NONCE_SIZE)
    firmware: str = ""
    git_sha: str = ""
    build: str = ""
    slot: str = ""
    uptime_ms: int = 0
    channel_map: list = field(default_factory=lambda: [0] * len(CHANNEL_SLOTS))
    mtu: int = 0
    authenticated: int = 0
    rc_source: int = 0
    TYPE = Type.HELLO_RSP
    FORMAT = "HHHH16s16s16s20s8sI12BHBB"
    STRINGS = {"firmware": 16, "git_sha": 16, "build": 20, "slot": 8}
    _COUNTS = {"channel_map": 12}

    def channels(self) -> dict[str, int]:
        return dict(zip(CHANNEL_SLOTS, self.channel_map))


@dataclass
class Auth(Message):
    hmac: bytes = bytes(HMAC_SIZE)
    TYPE = Type.AUTH
    FORMAT = "32s"


@dataclass
class Ping(Message):
    host_ms: int = 0
    token: int = 0
    TYPE = Type.PING
    FORMAT = "II"


@dataclass
class Pong(Message):
    host_ms: int = 0
    token: int = 0
    robot_ms: int = 0
    TYPE = Type.PONG
    FORMAT = "III"


@dataclass
class Result(Message):
    for_type: int = 0
    for_seq: int = 0
    code: int = 0
    text: str = ""
    TYPE = Type.RESULT
    FORMAT = "BBB40s"
    STRINGS = {"text": 40}

    @property
    def ok(self) -> bool:
        return self.code == Code.OK


@dataclass
class StreamCfg(Message):
    status_hz: int = 0
    live_samples: int = 0
    reserved: int = 0
    TYPE = Type.STREAM_CFG
    FORMAT = "BBH"


MOTOR_FORMAT = "BBHHhfff"
MOTOR_SIZE = struct.calcsize("<" + MOTOR_FORMAT)
# Status/NetworkSnapshot motors follow the firmware MotorRole index (src/motor_manager.h):
# FrontRight=10, BackRight=20, BackLeft=30, FrontLeft=40, ArmLeft=1, ArmRight=2 by default.
# Physically verified 2026-11-28: steering + turns right with 30/40 forward, the arms lifting
# the nose roll only 20/30 (rear axle). Use the reported `id` when in doubt.
MOTOR_ROLES = ("front_right", "back_right", "back_left", "front_left", "arm_left", "arm_right")


@dataclass
class Status(Message):
    uptime_ms: int = 0
    snapshot_seq: int = 0
    flags: int = 0
    rc_source: int = 0
    balance_state: int = 0
    rssi: int = 0
    lq: int = 0
    rc_age_ms: int = 0
    tilt: float = 0.0
    rate: float = 0.0
    setpoint: float = 0.0
    voltage: float = 0.0
    current: float = 0.0
    inner_fault: int = 0
    log_samples: int = 0
    balance_max_us: int = 0
    control_max_us: int = 0
    free_heap: int = 0
    motors: list = field(default_factory=lambda: [dict(id=0, flags=0, error=0, age_ms=0, temp_c10=0, pos=0.0, vel=0.0, torque=0.0) for _ in range(6)])
    channels: list = field(default_factory=lambda: [CRSF_MID] * 16)
    state_name: str = ""
    end_reason: str = ""
    boot_health: int = 0   # BOOT_HEALTH index; 0 from robots that predate the field
    posture: int = 0       # posture state | macro << 5; 0 ("off") from robots without CAP_POSTURE
    TYPE = Type.STATUS
    FORMAT = "IIHBBbBHfffffHHIII" + MOTOR_FORMAT * 6 + "16H12s24sBB"
    STRINGS = {"state_name": 12, "end_reason": 24}
    _COUNTS = {"motors": 6 * 8, "channels": 16}
    _MOTOR_KEYS = ("id", "flags", "error", "age_ms", "temp_c10", "pos", "vel", "torque")

    def _values(self) -> list:
        out = []
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name == "motors":
                for m in v:
                    out.extend(m[k] for k in self._MOTOR_KEYS)
            elif f.name in self.STRINGS:
                out.append(_pad(v, self.STRINGS[f.name]))
            elif isinstance(v, list):
                out.extend(v)
            else:
                out.append(v)
        return out

    @classmethod
    def unpack(cls, payload: bytes):
        obj = super().unpack(payload)
        flat = obj.motors
        obj.motors = [dict(zip(cls._MOTOR_KEYS, flat[i * 8:(i + 1) * 8])) for i in range(6)]
        return obj

    def has(self, flag: StatusFlag) -> bool:
        return bool(self.flags & flag)

    @property
    def posture_state(self) -> int:
        return self.posture & 0x1F

    @property
    def posture_name(self) -> str:
        i = self.posture_state
        return POSTURE_STATES[i] if i < len(POSTURE_STATES) else str(i)

    @property
    def macro_name(self) -> str:
        i = self.posture >> 5
        return MACROS[i] if i < len(MACROS) else str(i)

    def to_dict(self) -> dict:
        d = {f.name: getattr(self, f.name) for f in fields(self)}
        d["flag_names"] = [f.name.lower() for f in StatusFlag if self.flags & f]
        d["rc_source_name"] = RcSource(self.rc_source).name.lower() if self.rc_source in (0, 1) else str(self.rc_source)
        d["balance_state_name"] = BALANCE_STATES[self.balance_state] if self.balance_state < len(BALANCE_STATES) else str(self.balance_state)
        d["boot_health_name"] = BOOT_HEALTH[self.boot_health] if self.boot_health < len(BOOT_HEALTH) else str(self.boot_health)
        d["posture_name"] = self.posture_name
        d["macro_name"] = self.macro_name
        for role, m in zip(MOTOR_ROLES, d["motors"]):
            m["role"] = role
        return d


@dataclass
class RunEvent(Message):
    kind: int = 0
    reserved: int = 0
    marker: int = 0
    run_id: int = 0
    uptime_ms: int = 0
    text: str = ""
    TYPE = Type.RUN_EVENT
    FORMAT = "BBHII48s"
    STRINGS = {"text": 48}


@dataclass
class RcFrame(Message):
    channels: list = field(default_factory=lambda: [CRSF_MID] * 16)
    counter: int = 0
    flags: int = 0
    TYPE = Type.RC_FRAME
    FORMAT = "16HBB"
    _COUNTS = {"channels": 16}


@dataclass
class RcState(Message):
    source: int = 0
    reason: int = 0
    frame_age_ms: int = 0
    frames_received: int = 0
    frames_rejected: int = 0
    TYPE = Type.RC_STATE
    FORMAT = "BBHII"


@dataclass
class Note(Message):
    text: str = ""
    TYPE = Type.NOTE
    FORMAT = "64s"
    STRINGS = {"text": 64}


@dataclass
class LogInfo(Message):
    snapshot_id: int = 0
    size: int = 0
    crc32: int = 0
    schema: int = 0
    header_size: int = 0
    sample_size: int = 0
    reserved: int = 0
    sample_count: int = 0
    start_uptime_ms: int = 0
    end_uptime_ms: int = 0
    TYPE = Type.LOG_INFO
    FORMAT = "IIIHHHHIII"


@dataclass
class LogRead(Message):
    snapshot_id: int = 0
    offset: int = 0
    length: int = 0
    TYPE = Type.LOG_READ
    FORMAT = "III"


@dataclass
class LogDone(Message):
    snapshot_id: int = 0
    offset: int = 0
    length: int = 0
    code: int = 0
    TYPE = Type.LOG_DONE
    FORMAT = "IIIB"


@dataclass
class OtaBegin(Message):
    size: int = 0
    sha256: bytes = bytes(32)
    TYPE = Type.OTA_BEGIN
    FORMAT = "I32s"


@dataclass
class OtaAck(Message):
    next_offset: int = 0
    code: int = 0
    reserved: int = 0
    reserved2: int = 0
    TYPE = Type.OTA_ACK
    FORMAT = "IBBH"


@dataclass
class OtaResult(Message):
    code: int = 0
    reason: str = ""
    TYPE = Type.OTA_RESULT
    FORMAT = "B31s"
    STRINGS = {"reason": 31}


# Message classes by type for decode(); empty-payload requests decode to None.
MESSAGES: dict[int, type] = {
    cls.TYPE: cls for cls in (
        Hello, HelloRsp, Auth, Ping, Pong, Result, StreamCfg, Status, RunEvent,
        RcFrame, RcState, Note, LogInfo, LogRead, LogDone, OtaBegin, OtaAck, OtaResult,
    )
}
EMPTY_REQUESTS = {Type.STATUS_REQ, Type.RC_TAKE, Type.RC_RELEASE, Type.DISARM, Type.MARKER,
                  Type.LOG_INFO_REQ, Type.LOG_RELEASE, Type.OTA_END, Type.OTA_ABORT}

EXPECTED_SIZES = {
    "Hello": 20, "HelloRsp": 104, "Result": 43, "Status": 242, "RunEvent": 60, "RcFrame": 34,
    "RcState": 12, "LogInfo": 32, "LogDone": 13, "OtaBegin": 36, "OtaAck": 8, "OtaResult": 32,
}
assert MOTOR_SIZE == 20
for _cls in MESSAGES.values():
    if _cls.__name__ in EXPECTED_SIZES:
        assert _cls.struct_size() == EXPECTED_SIZES[_cls.__name__], _cls.__name__
    assert _cls.struct_size() <= MAX_PAYLOAD, _cls.__name__


# ---------------------------------------------------------------------------
# Frames
# ---------------------------------------------------------------------------
@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes = b""

    def encode(self) -> bytes:
        if len(self.payload) > MAX_PAYLOAD:
            raise ValueError(f"payload {len(self.payload)} > {MAX_PAYLOAD}")
        return bytes((int(self.type), self.seq & 0xFF)) + bytes(self.payload)

    @classmethod
    def decode(cls, data: bytes) -> "Frame":
        if len(data) < FRAME_HEADER or len(data) > MAX_FRAME:
            raise ValueError(f"bad frame length {len(data)}")
        return cls(data[0], data[1], bytes(data[2:]))

    def message(self):
        """Decode the payload into a Message (None for empty requests, raw bytes otherwise)."""
        cls = MESSAGES.get(self.type)
        if cls is not None:
            return cls.unpack(self.payload)
        if self.type in EMPTY_REQUESTS:
            return None
        return self.payload


def frame(msg_or_type, seq: int = 0, payload: bytes | None = None) -> Frame:
    if isinstance(msg_or_type, Message):
        return Frame(int(msg_or_type.TYPE), seq & 0xFF, msg_or_type.pack())
    return Frame(int(msg_or_type), seq & 0xFF, payload or b"")


def chunk_frame(type_: Type, seq: int, offset: int, data: bytes) -> Frame:
    if len(data) > MAX_CHUNK:
        raise ValueError("chunk too large")
    return Frame(int(type_), seq & 0xFF, struct.pack("<I", offset) + bytes(data))


def parse_chunk(payload: bytes) -> tuple[int, bytes]:
    if len(payload) < CHUNK_HEADER:
        raise ValueError("short chunk")
    return struct.unpack_from("<I", payload)[0], bytes(payload[CHUNK_HEADER:])


def live_sample(payload: bytes) -> tuple[int, bytes]:
    """Returns (sample_index, raw 240-byte BalanceSample)."""
    if len(payload) != 2 + SAMPLE_SIZE:
        raise ValueError(f"live sample payload {len(payload)} bytes")
    return struct.unpack_from("<H", payload)[0], bytes(payload[2:])


# ---------------------------------------------------------------------------
# Checksums, COBS and serial packets
# ---------------------------------------------------------------------------
def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data: bytes, previous: int = 0) -> int:
    return zlib.crc32(data, previous) & 0xFFFFFFFF


def cobs_encode(data: bytes) -> bytes:
    out = bytearray(b"\x00")
    code_pos, code = 0, 1
    for i, b in enumerate(data):
        if b:
            out.append(b)
            code += 1
        if not b or code == 0xFF:
            out[code_pos] = code
            code = 1
            code_pos = len(out)
            if not b or i + 1 < len(data):
                out.append(0)
    if code_pos < len(out):  # a final full block leaves no pending code byte
        out[code_pos] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0:
            raise ValueError("zero byte in COBS data")
        block = data[i:i + code - 1]
        if len(block) != code - 1 or 0 in block:
            raise ValueError("truncated COBS block")
        out += block
        i += code - 1
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def encode_packet(chan: int, body: bytes) -> bytes:
    if len(body) > MAX_FRAME:
        raise ValueError("packet body too large")
    raw = bytes((chan,)) + bytes(body)
    raw += struct.pack("<H", crc16(raw))
    return cobs_encode(raw) + b"\x00"


class PacketDecoder:
    """Incremental serial decoder; feed() yields (chan, body) for valid packets."""

    MAX_ENCODED = MAX_FRAME + 8

    def __init__(self) -> None:
        self._buf = bytearray()
        self._overflow = False
        self.errors = 0

    def feed(self, data: bytes) -> Iterator[tuple[int, bytes]]:
        for b in data:
            if b:
                if len(self._buf) < self.MAX_ENCODED:
                    self._buf.append(b)
                else:
                    self._overflow = True
                continue
            raw_cobs, overflow = bytes(self._buf), self._overflow
            self._buf, self._overflow = bytearray(), False
            if not raw_cobs:
                continue  # idle delimiter
            if overflow:
                self.errors += 1
                continue
            try:
                raw = cobs_decode(raw_cobs)
            except ValueError:
                self.errors += 1
                continue
            if len(raw) < 3 or crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
                self.errors += 1
                continue
            yield raw[0], raw[1:-2]


# ---------------------------------------------------------------------------
# Authentication
# ---------------------------------------------------------------------------
def auth_hmac(token: str | bytes, nonce: bytes) -> bytes:
    key = token.encode("utf-8") if isinstance(token, str) else bytes(token)
    return hmac.new(key, AUTH_CONTEXT + bytes(nonce), hashlib.sha256).digest()
