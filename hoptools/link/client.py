"""High-level robot session over the Core2 bridge: `RobotLink`.

    from hoptools.link import RobotLink
    with RobotLink("socket://127.0.0.1:5555") as link:   # or None to auto-detect the Core2
        hello = link.connect()                           # token from $HOPSCOTCH_API_TOKEN / secrets
        print(link.status().to_dict()["balance_state_name"], link.ping()["rtt_ms"])
        link.stream(status_hz=5, live=True)
        for sample in link.live.iter(duration=2.0):
            print(sample.index, sample.decode()["roll"])
        link.download_log()                              # verified telemetry_logs/bal_*_ble.bal

Robot behaviour (replies, auth, streaming, OTA ack/rewind rules) is defined
by src/link_session.cpp; message layouts by hoptools/link/protocol.py.
Telemetry callbacks and queues are filled on the transport's reader thread.
"""
from __future__ import annotations

import hashlib
import os
import queue
import random
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Generic, Iterator, TypeVar

from . import logfile
from . import protocol as P
from .errors import (AuthError, BridgeError, LinkClosed, LinkDisconnected, LinkError, LinkTimeout,
                     LogIntegrityError, OtaError, RobotRefused, VersionMismatch)
from .transport import BridgeConnection, Subscription

T = TypeVar("T")

TAKE_REPLIES = {P.RcReason.GRANTED} | {r for r in P.RcReason if r.name.startswith("DENIED_")}
RELEASE_REPLIES = {P.RcReason.RELEASED} | {r for r in P.RcReason if r.name.startswith("REVOKED_")}
OTA_ACK_TIMEOUT = 2.0
OTA_RESULT_TIMEOUT = 20.0


def _now_ms() -> int:
    return int(time.monotonic() * 1000) & 0xFFFFFFFF


def _fallback_decode(raw: bytes) -> dict[str, Any]:
    """Minimal BalanceSample decode used when hoptools.telemetry is not installed."""
    t_ms, = struct.unpack_from("<I", raw, 0)
    marker, = struct.unpack_from("<H", raw, 14)
    roll, roll_rate = struct.unpack_from("<ff", raw, 24)
    setpoint, = struct.unpack_from("<f", raw, 44)
    return dict(t_ms=t_ms, marker=marker, state=raw[18], roll=roll, roll_rate=roll_rate, setpoint=setpoint,
                _decoder="fallback")


def decode_sample(raw: bytes, schema: int = 13) -> dict[str, Any]:
    """Decodes one 240-byte BalanceSample with hoptools.telemetry, else a minimal fallback."""
    try:
        from hoptools.telemetry.schema import decode_sample as full  # type: ignore
    except ImportError:
        return _fallback_decode(raw)
    return full(raw, schema)


@dataclass
class LiveSample:
    """One `LiveSample` notification: robot sample index + the raw stored record."""

    index: int
    raw: bytes
    received: float            # host time.time()
    schema: int = 13

    def decode(self) -> dict[str, Any]:
        return decode_sample(self.raw, self.schema)

    def to_json(self) -> dict[str, Any]:
        return dict(kind="sample", index=self.index, host_time=round(self.received, 6),
                    sample=self.decode(), raw=self.raw.hex())


def run_event_dict(ev: P.RunEvent, received: float | None = None) -> dict[str, Any]:
    try:
        kind = P.RunEventKind(ev.kind).name.lower()
    except ValueError:
        kind = str(ev.kind)
    d = dict(kind="event", event=kind, marker=ev.marker, run_id=ev.run_id, uptime_ms=ev.uptime_ms, text=ev.text)
    if received is not None:
        d["host_time"] = round(received, 6)
    return d


def rc_state_dict(state: P.RcState) -> dict[str, Any]:
    def name(enum: type, value: int) -> str:
        try:
            return enum(value).name.lower()
        except ValueError:
            return str(value)
    return dict(source=name(P.RcSource, state.source), reason=name(P.RcReason, state.reason),
                frame_age_ms=state.frame_age_ms, frames_received=state.frames_received,
                frames_rejected=state.frames_rejected)


class TelemetryQueue(Generic[T]):
    """Bounded, drop-oldest queue with optional callbacks (called on the reader thread)."""

    def __init__(self, maxsize: int = 4096):
        self._items: deque[T] = deque()
        self._maxsize = maxsize
        self._cond = threading.Condition()
        self._callbacks: list[Callable[[T], None]] = []
        self.received = 0
        self.dropped = 0

    def put(self, item: T) -> None:
        with self._cond:
            if len(self._items) >= self._maxsize:
                self._items.popleft()
                self.dropped += 1
            self._items.append(item)
            self.received += 1
            callbacks = list(self._callbacks)
            self._cond.notify_all()
        for fn in callbacks:
            try:
                fn(item)
            except Exception:  # never let agent code kill the reader thread
                import logging
                logging.getLogger(__name__).exception("telemetry callback failed")

    def add_callback(self, fn: Callable[[T], None]) -> None:
        with self._cond:
            self._callbacks.append(fn)

    def remove_callback(self, fn: Callable[[T], None]) -> None:
        with self._cond:
            if fn in self._callbacks:
                self._callbacks.remove(fn)

    def get(self, timeout: float | None = None) -> T | None:
        """Oldest queued item, waiting up to `timeout` seconds (None = forever); None on timeout."""
        deadline = None if timeout is None else time.monotonic() + timeout
        with self._cond:
            while not self._items:
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0:
                    return None
                self._cond.wait(remaining)
            return self._items.popleft()

    def drain(self) -> list[T]:
        with self._cond:
            items = list(self._items)
            self._items.clear()
            return items

    def clear(self) -> None:
        self.drain()

    def __len__(self) -> int:
        with self._cond:
            return len(self._items)

    def iter(self, duration: float | None = None, idle_timeout: float | None = None) -> Iterator[T]:
        """Yields items until `duration` elapses or nothing arrives for `idle_timeout` seconds."""
        end = None if duration is None else time.monotonic() + duration
        while True:
            waits = [w for w in (idle_timeout, None if end is None else end - time.monotonic()) if w is not None]
            wait = min(waits) if waits else None
            if wait is not None and wait <= 0:
                return
            item = self.get(wait)
            if item is None:
                if end is not None and time.monotonic() >= end:
                    return
                if idle_timeout is not None:
                    return
                continue
            yield item


@dataclass
class LinkStats:
    live_received: int = 0
    live_gaps: int = 0              # missing sample indices (dropped notifications)
    live_gap_events: int = 0
    status_received: int = 0
    events_received: int = 0
    rc_states: int = 0
    texts: int = 0
    stop_pressed: int = 0
    disconnects: int = 0

    def as_dict(self) -> dict[str, int]:
        return dict(self.__dict__)


class RobotLink:
    """An authenticated robot session through the Core2 bridge.

    `port` is a serial device, a pyserial URL (``socket://127.0.0.1:N`` for
    the emulator), None to auto-detect, an already-open `BridgeConnection`,
    or any pyserial-like object. The token comes from `token`,
    ``$HOPSCOTCH_API_TOKEN`` or ``src/network_secrets.h``.
    """

    def __init__(self, port: Any = None, *, token: str | None = None, secrets_file: Path | None = None,
                 queue_size: int = 4096):
        if isinstance(port, BridgeConnection):
            self.conn = port.start()
        elif port is None or isinstance(port, str):
            self.conn = BridgeConnection.open(port)
        else:
            self.conn = BridgeConnection(port).start()
        self._token = token
        self._secrets_file = secrets_file
        self.hello: P.HelloRsp | None = None
        self.bridge_info: dict | None = None
        self.authenticated = False
        self.ble_connected: bool | None = None
        self.latest_status: P.Status | None = None
        self.rc_state: P.RcState | None = None
        self.stats = LinkStats()
        self.live: TelemetryQueue[LiveSample] = TelemetryQueue(queue_size)
        self.statuses: TelemetryQueue[P.Status] = TelemetryQueue(256)
        self.events: TelemetryQueue[P.RunEvent] = TelemetryQueue(256)
        self.rc_states: TelemetryQueue[P.RcState] = TelemetryQueue(256)
        self.texts: TelemetryQueue[str] = TelemetryQueue(256)
        self.last_transfer: dict[str, Any] = {}
        self._stream_cfg = (0, False)
        self._last_live_index: int | None = None
        self._session_listeners: list[Callable[[str, dict], None]] = []
        self.conn.add_frame_listener(self._on_frame)
        self.conn.add_event_listener(self._on_event)

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------
    def __enter__(self) -> "RobotLink":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def close(self) -> None:
        """Stops telemetry streaming (best effort) and closes the bridge port."""
        if self.conn.closed:
            return
        if self._stream_cfg != (0, False) and self.authenticated and self.ble_connected is not False:
            try:
                self.stream(0, False, timeout=0.5)
            except LinkError:
                pass
        self.conn.close()

    @property
    def schema(self) -> int:
        return self.hello.telemetry_schema if self.hello and self.hello.telemetry_schema else 13

    def resolve_token(self) -> str:
        if self._token:
            return self._token
        from .wifi import device_token
        try:
            self._token = device_token(self._secrets_file)
        except (ValueError, OSError) as exc:
            raise AuthError(str(exc)) from None
        return self._token

    def add_session_listener(self, fn: Callable[[str, dict], None]) -> None:
        """fn(kind, event) for bridge 'connected', 'disconnected', 'stop_pressed', '_closed' events."""
        self._session_listeners.append(fn)

    def remove_session_listener(self, fn: Callable[[str, dict], None]) -> None:
        if fn in self._session_listeners:
            self._session_listeners.remove(fn)

    # ------------------------------------------------------------------
    # reader-thread dispatch
    # ------------------------------------------------------------------
    def _on_event(self, event: dict) -> None:
        kind = event.get("evt")
        if kind == "connected":
            self.ble_connected = True
            self.authenticated = False   # a new BLE session always starts unauthenticated
        elif kind in ("disconnected", "_closed"):
            if self.ble_connected:
                self.stats.disconnects += 1
            self.ble_connected = False
            self.authenticated = False
        elif kind == "stop_pressed":
            self.stats.stop_pressed += 1
        elif kind == "status" and "state" in event:
            self.ble_connected = event["state"] == "connected"
            if not self.ble_connected:
                self.authenticated = False
        else:
            return
        for fn in list(self._session_listeners):
            try:
                fn(kind, event)
            except Exception:
                import logging
                logging.getLogger(__name__).exception("session listener failed")

    def _on_frame(self, frame: P.Frame) -> None:
        t = frame.type
        if t == P.Type.LIVE_SAMPLE:
            try:
                index, raw = P.live_sample(frame.payload)
            except ValueError:
                return
            last = self._last_live_index
            if last is not None and index > last + 1:
                self.stats.live_gaps += index - last - 1
                self.stats.live_gap_events += 1
            self._last_live_index = index
            self.stats.live_received += 1
            self.live.put(LiveSample(index, raw, time.time(), self.schema))
        elif t == P.Type.STATUS:
            status = P.Status.unpack(frame.payload)
            self.latest_status = status
            self.stats.status_received += 1
            self.statuses.put(status)
        elif t == P.Type.RUN_EVENT:
            ev = P.RunEvent.unpack(frame.payload)
            if ev.kind == P.RunEventKind.STARTED:
                self._last_live_index = None   # indices restart with each run
            self.stats.events_received += 1
            self.events.put(ev)
        elif t == P.Type.RC_STATE:
            state = P.RcState.unpack(frame.payload)
            self.rc_state = state
            self.stats.rc_states += 1
            self.rc_states.put(state)
        elif t == P.Type.TEXT:
            self.stats.texts += 1
            self.texts.put(frame.payload.decode("utf-8", "replace"))

    # ------------------------------------------------------------------
    # request plumbing
    # ------------------------------------------------------------------
    def send(self, type_: int, payload: bytes = b"") -> int:
        """Sends a raw frame (no reply expected); returns its seq."""
        return self.conn.send_frame(type_, payload)

    def request(self, type_: int, payload: bytes = b"", *, expect: tuple = (), timeout: float = 2.0,
                attempts: int = 1, match: Callable[[P.Frame], bool] | None = None) -> P.Frame:
        """Sends a request and returns the first reply frame.

        A reply is a frame whose type is in `expect` (and satisfies `match`),
        or a `Result` for this exact (type, seq). A non-Ok Result raises
        RobotRefused. Timeouts are retried `attempts` times (idempotent requests only).
        """
        if self.ble_connected is False:
            raise LinkDisconnected("robot not connected (the bridge reports no BLE link); "
                                   "wait for it or call reconnect()")
        last: LinkError | None = None
        for _ in range(max(1, attempts)):
            box: dict[str, int] = {}

            def predicate(f: P.Frame) -> bool:
                if f.type == P.Type.RESULT and len(f.payload) >= 2:
                    return f.payload[0] == int(type_) and f.payload[1] == box.get("seq", -1)
                return f.type in expect and (match is None or match(f))

            with self.conn.subscribe_frames(predicate) as sub:
                self.conn.send_frame(type_, payload, prepare=lambda s: box.__setitem__("seq", s))
                try:
                    reply = sub.get(timeout, what=f"reply to {P.Type(type_).name}")
                except LinkTimeout as exc:
                    last = exc
                    continue
            if reply.type == P.Type.RESULT:
                result = P.Result.unpack(reply.payload)
                if not result.ok:
                    raise RobotRefused(result.code, result.text, int(type_))
            return reply
        assert last is not None
        raise last

    def _result(self, type_: int, payload: bytes = b"", **kw: Any) -> P.Result:
        return P.Result.unpack(self.request(type_, payload, **kw).payload)

    def require_auth(self) -> None:
        if not self.authenticated:
            raise AuthError("not authenticated; call connect() with a valid token first")

    def _require_capability(self, cap: P.Capability, what: str) -> None:
        if self.hello is not None and not (self.hello.capabilities & cap):
            raise RobotRefused(P.Code.UNSUPPORTED, f"robot firmware lacks {what}")

    # ------------------------------------------------------------------
    # session
    # ------------------------------------------------------------------
    def bridge_hello(self, timeout: float = 5.0) -> dict:
        """Asks the bridge to identify itself (retried until `timeout`)."""
        deadline = time.monotonic() + timeout
        while True:
            try:
                info = self.conn.bridge_command({"cmd": "hello"}, "hello", timeout=min(1.0, max(0.1, deadline - time.monotonic())))
                self.bridge_info = info
                return info  # type: ignore[return-value]
            except LinkTimeout:
                if time.monotonic() >= deadline:
                    raise BridgeError(f"no reply from a bridge on {self.conn.name}; is the Core2 bridge firmware running?") from None

    def bridge_status(self, timeout: float = 2.0) -> dict:
        event = self.conn.bridge_command({"cmd": "status"}, "status", timeout=timeout)
        assert event is not None
        return event

    def ensure_ble(self, timeout: float = 15.0) -> dict:
        """Waits until the bridge reports a BLE connection to the robot, requesting one if idle."""
        deadline = time.monotonic() + timeout
        with self.conn.subscribe_events(lambda e: e.get("evt") in ("connected", "_closed")) as sub:
            status = self.bridge_status()
            if status.get("state") == "connected":
                return status
            requested = False
            while True:
                if not requested and status.get("state") not in ("scanning", "connecting"):
                    self.conn.send_bridge({"cmd": "connect"})
                    requested = True
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise LinkTimeout(f"bridge did not connect to the robot within {timeout:.0f} s "
                                      f"(last state {status.get('state')!r}); is the robot powered and advertising?")
                try:
                    event = sub.get(min(remaining, 3.0), what="BLE connection")
                except LinkTimeout:
                    status = self.bridge_status()
                    if status.get("state") == "connected":
                        return status
                    requested = requested and status.get("state") in ("scanning", "connecting")
                    continue
                if event.get("evt") == "_closed":
                    raise LinkClosed("bridge connection lost")
                self.ble_connected = True
                return event

    def say_hello(self, timeout: float = 1.5, attempts: int = 3) -> P.HelloRsp:
        """Hello -> HelloRsp (fresh nonce); checks the protocol version.

        A Hello starts a NEW robot session: authentication is dropped, streams
        stop and any link RC control is revoked (motors disarmed). Use it only
        when (re)connecting, never while a VirtualTransmitter is in control.
        """
        reply = self.request(P.Type.HELLO, P.Hello().pack(), expect=(P.Type.HELLO_RSP,),
                             timeout=timeout, attempts=attempts)
        hello = P.HelloRsp.unpack(reply.payload)
        if hello.protocol_version != P.PROTOCOL_VERSION:
            raise VersionMismatch(f"robot speaks link protocol {hello.protocol_version}, host {P.PROTOCOL_VERSION}")
        self.hello = hello
        return hello

    def authenticate(self, token: str | None = None) -> None:
        """Auth with HMAC-SHA256(token, context || nonce) of the latest HelloRsp."""
        if self.hello is None:
            self.say_hello()
        assert self.hello is not None
        key = token or self.resolve_token()
        try:
            self._result(P.Type.AUTH, P.Auth(P.auth_hmac(key, self.hello.nonce)).pack(), timeout=2.0)
        except RobotRefused as exc:
            self.authenticated = False
            if exc.code == P.Code.UNAUTHORIZED:
                raise AuthError("robot rejected the token (HOPSCOTCH_API_TOKEN mismatch)") from None
            raise AuthError(str(exc)) from None
        self.authenticated = True
        self._token = key

    def connect(self, token: str | None = None, *, authenticate: bool = True, timeout: float = 15.0) -> P.HelloRsp:
        """Bridge hello, wait for BLE, Hello (version check), then Auth unless `authenticate=False`."""
        if token:
            self._token = token
        self.bridge_hello(timeout=min(timeout, 5.0))
        self.ensure_ble(timeout)
        hello = self.say_hello()
        if authenticate:
            self.authenticate()
        return hello

    def reconnect(self, timeout: float = 30.0) -> P.HelloRsp:
        """After a BLE drop: wait for the bridge to reconnect, Hello, re-auth, restore streaming."""
        self.ensure_ble(timeout)
        hello = self.say_hello()
        if self._token:
            self.authenticate()
            hz, live = self._stream_cfg
            if hz or live:
                self.stream(hz, live)
        return hello

    # ------------------------------------------------------------------
    # basic requests
    # ------------------------------------------------------------------
    def status(self, timeout: float = 2.0) -> P.Status:
        """Requests a fresh `Status` snapshot (allowed unauthenticated).

        While a status stream is running, a streamed frame that was already in
        flight would otherwise satisfy the request with data up to ~100 ms old
        (seen on hardware right after an RC revoke). Only a snapshot newer than
        every one received before the request counts.
        """
        seen = self.latest_status
        floor_seq, floor_up = (seen.snapshot_seq, seen.uptime_ms) if seen is not None else (None, None)

        def newer(f: P.Frame) -> bool:
            if floor_seq is None:
                return True
            s = P.Status.unpack(f.payload)
            # snapshot_seq restarts on reboot; uptime going backwards means a new boot.
            return s.snapshot_seq > floor_seq or s.uptime_ms < floor_up
        reply = self.request(P.Type.STATUS_REQ, expect=(P.Type.STATUS,), timeout=timeout, attempts=2, match=newer)
        return P.Status.unpack(reply.payload)

    def ping(self, timeout: float = 2.0) -> dict[str, Any]:
        """Round trip host -> bridge -> robot -> host. Returns rtt_ms and robot_ms."""
        token = random.getrandbits(32)
        started = time.perf_counter()
        reply = self.request(P.Type.PING, P.Ping(_now_ms(), token).pack(), expect=(P.Type.PONG,), timeout=timeout,
                             match=lambda f: P.Pong.unpack(f.payload).token == token)
        rtt = time.perf_counter() - started
        pong = P.Pong.unpack(reply.payload)
        return dict(rtt_ms=round(rtt * 1000, 3), robot_ms=pong.robot_ms)

    def stream(self, status_hz: int = 0, live: bool = False, timeout: float = 2.0) -> None:
        """Configures periodic Status (0-20 Hz) and LiveSample streaming."""
        hz = max(0, min(int(status_hz), P.MAX_STATUS_HZ))
        self._result(P.Type.STREAM_CFG, P.StreamCfg(hz, 1 if live else 0).pack(), timeout=timeout, attempts=2)
        self._stream_cfg = (hz, bool(live))

    def disarm(self, timeout: float = 2.0) -> P.Result:
        """Disarms everything and revokes link control (allowed unauthenticated)."""
        return self._result(P.Type.DISARM, timeout=timeout, attempts=3)

    def marker(self, timeout: float = 2.0) -> P.Result:
        """Numbered event marker in the running balance log (NotAllowed when not balancing)."""
        try:
            return self._result(P.Type.MARKER, timeout=timeout)
        except RobotRefused as exc:
            if exc.code == P.Code.NOT_ALLOWED and not exc.text:
                raise RobotRefused(exc.code, "markers are only accepted while balancing", P.Type.MARKER) from None
            raise

    def note(self, text: str, timeout: float = 2.0) -> P.Result:
        """Sets the test note recorded with the next run (like `bal note`), at most 63 UTF-8 bytes."""
        raw = text.encode("utf-8")[:63]
        return self._result(P.Type.NOTE, P.Note(raw.decode("utf-8", "ignore")).pack(), timeout=timeout)

    def wait_status(self, predicate: Callable[[P.Status], bool], timeout: float, interval: float = 0.05,
                    what: str = "robot state") -> P.Status:
        """Polls status() until `predicate` holds; raises LinkTimeout with the last state."""
        deadline = time.monotonic() + timeout
        while True:
            status = self.status()
            if predicate(status):
                return status
            if time.monotonic() >= deadline:
                d = status.to_dict()
                raise LinkTimeout(f"timed out waiting for {what}: state={d['balance_state_name']} "
                                  f"flags={d['flag_names']} end_reason={status.end_reason!r}")
            time.sleep(interval)

    # ------------------------------------------------------------------
    # virtual RC primitives (see rc.VirtualTransmitter for the safe API)
    # ------------------------------------------------------------------
    def send_rc_frame(self, channels: list[int], counter: int = 0, flags: int = 0) -> int:
        return self.conn.send_frame(P.Type.RC_FRAME, P.RcFrame(list(channels), counter & 0xFF, flags).pack())

    def _rc_request(self, type_: int, reasons: set, timeout: float) -> P.RcState:
        def predicate(f: P.Frame) -> bool:
            return f.type == P.Type.RC_STATE and P.RcState.unpack(f.payload).reason in reasons
        with self.conn.subscribe_frames(predicate) as sub:
            self.conn.send_frame(type_)
            reply = sub.get(timeout, what=f"RcState after {P.Type(type_).name}")
        return P.RcState.unpack(reply.payload)

    def rc_take(self, timeout: float = 2.0) -> P.RcState:
        """Sends RcTake and returns the robot's verdict (granted or denied_*); does not raise on denial."""
        return self._rc_request(P.Type.RC_TAKE, TAKE_REPLIES, timeout)

    def rc_release(self, timeout: float = 2.0) -> P.RcState:
        """Sends RcRelease (the robot disarms first) and returns the resulting RcState."""
        return self._rc_request(P.Type.RC_RELEASE, RELEASE_REPLIES, timeout)

    # ------------------------------------------------------------------
    # saved-run download
    # ------------------------------------------------------------------
    def log_info(self, timeout: float = 5.0) -> P.LogInfo:
        """Snapshots the saved run into robot PSRAM (needs disarmed) and returns its size/CRC."""
        self.require_auth()
        self._require_capability(P.Capability.LOG_DOWNLOAD, "log download")
        reply = self.request(P.Type.LOG_INFO_REQ, expect=(P.Type.LOG_INFO,), timeout=timeout, attempts=2)
        return P.LogInfo.unpack(reply.payload)

    def log_release(self, timeout: float = 2.0) -> None:
        self._result(P.Type.LOG_RELEASE, timeout=timeout, attempts=2)

    def fetch_log(self, *, progress: Callable[[int, int], None] | None = None, window: int = P.LOG_MAX_READ,
                  idle_timeout: float = 1.5, max_stalls: int = 10, release: bool = True) -> tuple[bytes, dict]:
        """Downloads and verifies the saved run; returns (bytes, info). Writes nothing."""
        window = max(P.MAX_CHUNK, min(int(window), P.LOG_MAX_READ))
        info = self.log_info()
        size = info.size
        buf, have = bytearray(size), bytearray(size)
        ones = b"\x01" * P.MAX_CHUNK
        stats = dict(requests=0, rerequests=0, stalls=0, duplicate_bytes=0, chunks=0, snapshot_refresh=0)
        received = 0
        started = time.monotonic()

        def wanted(f: P.Frame) -> bool:
            return f.type in (P.Type.LOG_DATA, P.Type.LOG_DONE) or (
                f.type == P.Type.RESULT and len(f.payload) >= 1 and f.payload[0] == P.Type.LOG_READ)

        def missing_ranges() -> list[tuple[int, int]]:
            out, pos = [], have.find(0)
            while pos != -1:
                end = have.find(1, pos)
                end = size if end == -1 else end
                out.append((pos, end))
                pos = have.find(0, end)
            return out

        with self.conn.subscribe_frames(wanted) as sub:
            first_pass = True
            idle_rounds = 0
            while True:
                ranges = missing_ranges()
                if not ranges:
                    break
                before = received
                for start, end in ranges:
                    pos = start
                    while pos < end:
                        length = min(window, end - pos)
                        stats["requests"] += 1
                        if not first_pass:
                            stats["rerequests"] += 1
                        box: dict[str, int] = {}
                        self.conn.send_frame(P.Type.LOG_READ, P.LogRead(info.snapshot_id, pos, length).pack(),
                                             prepare=lambda s: box.__setitem__("seq", s))
                        while True:
                            try:
                                f = sub.get(idle_timeout, what="LogData")
                            except LinkTimeout:
                                stats["stalls"] += 1
                                break
                            if f.type == P.Type.LOG_DATA:
                                off, chunk = P.parse_chunk(f.payload)
                                n = len(chunk)
                                if off + n > size:
                                    continue
                                new = n - have.count(1, off, off + n) if n else 0
                                stats["duplicate_bytes"] += n - new
                                buf[off:off + n] = chunk
                                have[off:off + n] = ones[:n]
                                received += new
                                stats["chunks"] += 1
                                if progress and new:
                                    progress(received, size)
                            elif f.type == P.Type.LOG_DONE:
                                done = P.LogDone.unpack(f.payload)
                                if done.offset == pos and done.snapshot_id == info.snapshot_id:
                                    if done.code != P.Code.OK:
                                        raise RobotRefused(done.code, "log read failed", P.Type.LOG_READ)
                                    break
                            else:  # Result for a LogRead
                                result = P.Result.unpack(f.payload)
                                if result.for_seq != box.get("seq"):
                                    continue
                                if result.code == P.Code.NO_DATA:
                                    # Snapshot lost (e.g. a reconnect released it); re-snapshot and continue
                                    fresh = self.log_info()
                                    if (fresh.size, fresh.crc32) != (info.size, info.crc32):
                                        raise LogIntegrityError("saved run changed during download")
                                    info = fresh
                                    stats["snapshot_refresh"] += 1
                                    break
                                raise RobotRefused(result.code, result.text, P.Type.LOG_READ)
                        pos += length
                first_pass = False
                idle_rounds = idle_rounds + 1 if received == before else 0
                if idle_rounds > max_stalls:
                    raise LinkTimeout(f"log download stalled at {received}/{size} bytes")
        data = bytes(buf)
        summary = logfile.verify_bal(data, expected_size=info.size, expected_crc=info.crc32)
        seconds = time.monotonic() - started
        if release:
            try:
                self.log_release()
            except LinkError:
                pass
        out = dict(summary.as_dict(), transport="ble", seconds=round(seconds, 3),
                   bytes_per_second=round(size / seconds) if seconds > 0 else None, **stats)
        self.last_transfer = out
        return data, out

    def download_log(self, path: Path | str | None = None, *, directory: Path | None = None,
                     progress: Callable[[int, int], None] | None = None, **kw: Any) -> Path:
        """Downloads, verifies (size, CRC-32, BAL2 magic + FNV) and saves the saved run as .bal.

        Writes atomically and never overwrites an existing file. Default path:
        telemetry_logs/bal_<UTC>Z_ble.bal. Details in `last_transfer`.
        """
        if path is not None and Path(path).exists():
            raise FileExistsError(f"refusing to overwrite {path}")
        data, info = self.fetch_log(progress=progress, **kw)
        dest = logfile.save_bal(data, Path(path) if path else logfile.default_log_path("ble", directory))
        self.last_transfer["path"] = str(dest)
        return dest

    # ------------------------------------------------------------------
    # firmware update
    # ------------------------------------------------------------------
    def ota(self, image: Path | str | bytes, *, manifest: dict | Path | None = None,
            progress: Callable[[int, int], None] | None = None, reconnect_timeout: float = 60.0,
            ack_timeout: float = OTA_ACK_TIMEOUT, max_stalls: int = 8) -> dict[str, Any]:
        """Application-only OTA over the link, then verifies the robot rebooted into the other slot.

        The image is validated like scripts/robot_wifi.py (ESP header 0xE9,
        SHA-256 trailer, optional manifest match) before anything is sent.
        At most 8 KiB is unacknowledged; `OtaAck(code=Busy)` rewinds to
        `next_offset`; a silent stall resends from the last acknowledged
        offset. Ctrl-C (or any error) sends OtaAbort.
        """
        from ..firmware import application_identity, load_manifest

        data = Path(image).read_bytes() if isinstance(image, (str, Path)) else bytes(image)
        if isinstance(manifest, (str, Path)):
            manifest = load_manifest(Path(manifest))
        identity = application_identity(data, manifest)  # raises ImageError
        self.require_auth()
        self._require_capability(P.Capability.OTA, "link OTA")
        # Check before anything else, and never send Hello here: a Hello starts
        # a new robot session, which revokes link RC control (and disarms).
        # The slot/identity cannot change without a reboot, so this session's
        # HelloRsp is current.
        status = self.status()
        _require_ota_idle(status)
        before = self.hello
        size = len(data)
        sha = hashlib.sha256(data).digest()
        report: dict[str, Any] = dict(application=identity, old_slot=before.slot, old_git_sha=before.git_sha,
                                      old_build=before.build, bytes=size, rewinds=0, stalls=0, probes=0,
                                      resent_bytes=0)
        started = time.monotonic()

        def wanted(f: P.Frame) -> bool:
            if f.type in (P.Type.OTA_ACK, P.Type.OTA_RESULT):
                return True
            return f.type == P.Type.RESULT and len(f.payload) >= 1 and f.payload[0] in (
                P.Type.OTA_BEGIN, P.Type.OTA_DATA, P.Type.OTA_END)

        active = False
        reboot_events = self.conn.subscribe_events(lambda e: e.get("evt") in ("connected", "disconnected", "_closed"))
        try:
            with self.conn.subscribe_frames(wanted) as sub:
                self.conn.send_frame(P.Type.OTA_BEGIN, P.OtaBegin(size, sha).pack())
                deadline = time.monotonic() + 5.0
                while True:   # skip stale acks/results from an earlier, aborted update
                    reply = sub.get(max(0.01, deadline - time.monotonic()), what="OtaAck for OtaBegin")
                    if reply.type == P.Type.RESULT:
                        r = P.Result.unpack(reply.payload)
                        if r.for_type == P.Type.OTA_BEGIN:
                            raise RobotRefused(r.code, r.text, P.Type.OTA_BEGIN)
                    elif reply.type == P.Type.OTA_ACK and P.OtaAck.unpack(reply.payload).next_offset == 0:
                        break
                active = True
                acked = sent = 0
                highest_sent = 0
                stalls = 0
                while acked < size:
                    while sent < size:
                        n = min(P.MAX_CHUNK, size - sent)
                        if sent + n - acked > P.OTA_MAX_WINDOW:
                            break
                        self.conn.send_frame(P.Type.OTA_DATA, struct.pack("<I", sent) + data[sent:sent + n])
                        if sent < highest_sent:
                            report["resent_bytes"] += n
                        sent += n
                        highest_sent = max(highest_sent, sent)
                    try:
                        f = sub.get(ack_timeout, what="OtaAck")
                    except LinkTimeout:
                        stalls += 1
                        report["stalls"] += 1
                        if stalls > max_stalls:
                            raise OtaError(f"update stalled at {acked}/{size} bytes") from None
                        if highest_sent >= size:
                            # Everything went out once, so an ack was lost. A frame past the end
                            # always provokes OtaAck(next_offset=robot position, Busy) once per
                            # position; if even that stays silent, let OtaEnd's size+SHA check decide.
                            if stalls >= 3:
                                break
                            report["probes"] += 1
                            self.conn.send_frame(P.Type.OTA_DATA, struct.pack("<I", size + 1))
                        sent = acked      # robot ignores duplicates below its write position
                        continue
                    if f.type == P.Type.OTA_ACK:
                        ack = P.OtaAck.unpack(f.payload)
                        if ack.code == P.Code.BUSY:      # gap: resend from the robot's position
                            report["rewinds"] += 1
                            acked = sent = ack.next_offset
                        elif ack.code == P.Code.OK:
                            if ack.next_offset > acked:
                                acked = ack.next_offset
                                stalls = 0
                                if progress:
                                    progress(acked, size)
                        else:
                            raise OtaError(f"robot OtaAck code {ack.code} at {ack.next_offset}")
                    elif f.type == P.Type.OTA_RESULT:
                        r = P.OtaResult.unpack(f.payload)
                        active = False
                        raise OtaError(f"robot aborted the update: {r.reason} (code {r.code})")
                    else:
                        r = P.Result.unpack(f.payload)
                        if r.for_type == P.Type.OTA_DATA:
                            active = False          # "no update active"
                        raise RobotRefused(r.code, r.text, r.for_type)
                report["transfer_seconds"] = round(time.monotonic() - started, 3)
                self.conn.send_frame(P.Type.OTA_END)
                while True:
                    f = sub.get(OTA_RESULT_TIMEOUT, what="OtaResult")
                    if f.type == P.Type.OTA_RESULT:
                        break
                    if f.type == P.Type.RESULT:
                        r = P.Result.unpack(f.payload)
                        raise RobotRefused(r.code, r.text, r.for_type)
                active = False
                result = P.OtaResult.unpack(f.payload)
                report["robot_result"] = result.reason
                if result.code != P.Code.OK:
                    raise OtaError(f"robot rejected the image: {result.reason} (code {result.code})")
        except BaseException:
            if active and not self.conn.closed and self.ble_connected is not False:
                try:
                    self.conn.send_frame(P.Type.OTA_ABORT)
                except LinkError:
                    pass
            reboot_events.close()
            raise
        report["throughput_bytes_per_second"] = round(size / max(report["transfer_seconds"], 1e-6))
        try:
            self._wait_reboot(reboot_events, reconnect_timeout)
        finally:
            reboot_events.close()
        after = self.say_hello(attempts=5)
        self.authenticate()
        report.update(new_slot=after.slot, new_git_sha=after.git_sha, new_build=after.build,
                      total_seconds=round(time.monotonic() - started, 3))
        if after.slot == before.slot:
            raise OtaError(f"robot came back on the same slot {after.slot!r}; the new image did not boot "
                           "(rollback?). Inspect before retrying.")
        report["status_after"] = _brief_status(self.status())
        commit = (manifest or {}).get("source_commit") if isinstance(manifest, dict) else None
        if commit and after.git_sha and after.git_sha not in ("emulator", "unknown"):
            report["git_sha_matches_manifest"] = commit.startswith(after.git_sha.split("-")[0])
        self.last_transfer = report
        return report

    def _wait_reboot(self, events: Subscription, timeout: float) -> None:
        deadline = time.monotonic() + timeout
        saw_disconnect = False
        nudged = False
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise OtaError("robot did not reconnect after the update; check the bridge display, then "
                               "`hop link status` before retrying")
            try:
                ev = events.get(min(remaining, 5.0), what="robot reconnect")
            except LinkTimeout:
                if saw_disconnect and not nudged:
                    try:
                        self.conn.send_bridge({"cmd": "connect"})   # in case auto-reconnect is off
                    except LinkError:
                        pass
                    nudged = True
                continue
            kind = ev.get("evt")
            if kind == "_closed":
                raise LinkClosed("bridge connection lost while the robot rebooted")
            if kind == "disconnected":
                saw_disconnect = True
            elif kind == "connected" and saw_disconnect:
                return


def _brief_status(status: P.Status) -> dict[str, Any]:
    d = status.to_dict()
    return dict(flags=d["flag_names"], balance_state=d["balance_state_name"], rc_source=d["rc_source_name"],
                voltage=round(status.voltage, 2))


def _require_ota_idle(status: P.Status) -> None:
    blocking = [f.name.lower() for f in (P.StatusFlag.DRIVE_ARMED, P.StatusFlag.ARM_ARMED, P.StatusFlag.ARMING,
                                          P.StatusFlag.BALANCE_ACTIVE, P.StatusFlag.SAVING_LOG,
                                          P.StatusFlag.MAINTENANCE, P.StatusFlag.CALIBRATION,
                                          P.StatusFlag.TEST_MODE, P.StatusFlag.SIMULATION) if status.flags & f]
    if blocking or not status.flags & P.StatusFlag.MAINTENANCE_ALLOWED:
        raise OtaError("robot is not idle and disarmed for an update: " + (", ".join(blocking) or "maintenance not allowed"))


def connect(port: Any = None, token: str | None = None, **kw: Any) -> RobotLink:
    """Opens the bridge and returns a connected, authenticated RobotLink (caller closes it)."""
    link = RobotLink(port, token=token, **kw)
    try:
        link.connect()
    except BaseException:
        link.close()
        raise
    return link
