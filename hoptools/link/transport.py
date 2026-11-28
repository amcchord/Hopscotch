"""USB-serial transport to the Core2 BLE bridge (docs/LINK_PROTOCOL.md).

`BridgeConnection` owns one pyserial-like port (a real ``/dev/cu.*`` device at
921600 baud, or a ``socket://host:port`` URL such as the native emulator). A
background reader thread decodes COBS packets: channel 0 carries robot link
frames, channel 1 carries bridge JSON events. Sends are thread-safe and number
link frames with the host's own sequence counter.

pyserial is imported lazily so the rest of ``hoptools`` works without it.
"""
from __future__ import annotations

import json
import logging
import os
import queue
import select
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, Iterable, Protocol

from . import protocol as P
from .errors import BridgeError, LinkClosed, LinkDisconnected, LinkTimeout

log = logging.getLogger(__name__)

PORT_ENV = "HOPSCOTCH_BRIDGE_PORT"
# USB-UART chips used by M5Stack Core2 boards (CP2104 on v1.0, CH9102 on v1.1).
# The robot's own ESP32-S3 native USB (VID 0x303A) is deliberately not matched.
BRIDGE_USB_VIDS = {0x10C4: "Silicon Labs CP210x", 0x1A86: "WCH CH9102/CH340"}


class SerialLike(Protocol):
    """The subset of the pyserial API used here."""

    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int | None: ...
    def close(self) -> None: ...
    @property
    def in_waiting(self) -> int: ...


def _import_serial():
    try:
        import serial  # type: ignore
    except ImportError as exc:  # pragma: no cover - depends on environment
        raise BridgeError("pyserial is required for the link (pip install -r requirements-dev.txt, "
                          "or run with .venv/bin/python)") from exc
    return serial


def find_bridge_ports() -> list[Any]:
    """Returns pyserial ListPortInfo entries that look like a Core2 bridge."""
    serial = _import_serial()
    from serial.tools import list_ports  # type: ignore

    found = [p for p in list_ports.comports() if p.vid in BRIDGE_USB_VIDS]
    # macOS lists each device as both /dev/cu.* and /dev/tty.*; prefer callout devices.
    cu = [p for p in found if "/dev/cu." in p.device]
    del serial
    return cu or found


def detect_port(explicit: str | None = None) -> str:
    """Resolves the bridge port: explicit argument, then $HOPSCOTCH_BRIDGE_PORT, then USB scan."""
    if explicit:
        return explicit
    env = os.environ.get(PORT_ENV)
    if env:
        return env
    ports = find_bridge_ports()
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        raise BridgeError("No Core2 bridge found (CP210x/CH9102 USB serial). Attach it, pass --port, "
                          f"or set {PORT_ENV}. For the emulator use --port socket://127.0.0.1:PORT")
    names = ", ".join(f"{p.device} ({p.description})" for p in ports)
    raise BridgeError(f"Several possible bridges: {names}. Pass --port or set {PORT_ENV}")


def open_port(url_or_device: str, baudrate: int = P.SERIAL_BAUD) -> Any:
    """Opens a real serial device or any pyserial URL (socket://, loop://) in non-blocking mode."""
    serial = _import_serial()
    try:
        port = serial.serial_for_url(url_or_device, baudrate=baudrate, timeout=0, write_timeout=2,
                                     do_not_open=True)
        # Leave DTR/RTS at pyserial's defaults. Measured on the Core2 (CH9102,
        # macOS, 2026-11-28): the OS raises both lines together on open, which
        # the ESP32 auto-program circuit ignores, so the bridge keeps running and
        # stays connected. Forcing them low after open reset the Core2 every
        # time (uptime back to ~1 s, BLE link dropped, first request lost).
        port.open()
        return port
    except (serial.SerialException, OSError, ValueError) as exc:
        raise LinkClosed(f"cannot open {url_or_device}: {exc}") from exc


class Subscription:
    """Collects items (frames or bridge events) that match a predicate.

    Created by `BridgeConnection.subscribe_frames` / `subscribe_events`; use as
    a context manager so it is always unregistered.
    """

    _FAIL = object()

    def __init__(self, owner: "_Dispatcher", predicate: Callable[[Any], bool], maxsize: int = 0):
        self._owner = owner
        self.predicate = predicate
        self._queue: queue.Queue = queue.Queue(maxsize)
        self._error: BaseException | None = None
        self.dropped = 0

    def offer(self, item: Any) -> None:
        try:
            if not self.predicate(item):
                return
        except Exception:  # a bad predicate must never kill the reader thread
            log.exception("subscription predicate failed")
            return
        try:
            self._queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def fail(self, exc: BaseException) -> None:
        self._error = exc
        try:
            self._queue.put_nowait(self._FAIL)
        except queue.Full:
            pass

    def get(self, timeout: float | None, what: str = "reply") -> Any:
        """Next matching item; raises LinkTimeout, or the failure passed to fail()."""
        try:
            item = self._queue.get(timeout=timeout)
        except queue.Empty:
            if self._error is not None:
                raise self._error
            raise LinkTimeout(f"timed out after {timeout:.1f} s waiting for {what}") from None
        if item is self._FAIL:
            assert self._error is not None
            raise self._error
        return item

    def poll(self) -> Any | None:
        """Non-blocking get; returns None when empty (raises a recorded failure)."""
        try:
            item = self._queue.get_nowait()
        except queue.Empty:
            return None
        if item is self._FAIL:
            assert self._error is not None
            raise self._error
        return item

    def close(self) -> None:
        self._owner.unsubscribe(self)

    def __enter__(self) -> "Subscription":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class _Dispatcher:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._subs: list[Subscription] = []
        self._listeners: list[Callable[[Any], None]] = []

    def subscribe(self, predicate: Callable[[Any], bool], maxsize: int = 0) -> Subscription:
        sub = Subscription(self, predicate, maxsize)
        with self._lock:
            self._subs.append(sub)
        return sub

    def unsubscribe(self, sub: Subscription) -> None:
        with self._lock:
            if sub in self._subs:
                self._subs.remove(sub)

    def add_listener(self, fn: Callable[[Any], None]) -> None:
        with self._lock:
            self._listeners.append(fn)

    def remove_listener(self, fn: Callable[[Any], None]) -> None:
        with self._lock:
            if fn in self._listeners:
                self._listeners.remove(fn)

    def dispatch(self, item: Any) -> None:
        with self._lock:
            listeners, subs = list(self._listeners), list(self._subs)
        for fn in listeners:
            try:
                fn(item)
            except Exception:
                log.exception("link listener failed")
        for sub in subs:
            sub.offer(item)

    def fail_all(self, exc: BaseException, only: Callable[[Subscription], bool] | None = None) -> None:
        with self._lock:
            subs = list(self._subs)
        for sub in subs:
            if only is None or only(sub):
                sub.fail(exc)


@dataclass
class TransportStats:
    rx_bytes: int = 0
    tx_bytes: int = 0
    rx_frames: int = 0
    tx_frames: int = 0
    rx_events: int = 0
    tx_commands: int = 0
    rx_bad_packets: int = 0      # COBS/CRC failures
    rx_bad_frames: int = 0       # valid packets with an impossible frame length
    rx_bad_json: int = 0
    robot_seq_gaps: int = 0      # robot->host frames missing according to seq

    def as_dict(self) -> dict[str, int]:
        return dict(self.__dict__)


class BridgeConnection:
    """Packet transport to the Core2 bridge over a pyserial-like object.

    Frames from the robot are delivered to frame listeners/subscriptions as
    `protocol.Frame`; bridge events are dicts (also queued on `events`).
    Listener callbacks run on the reader thread: keep them short.
    """

    def __init__(self, port: SerialLike, *, name: str = "", close_port: bool = True,
                 event_queue_size: int = 256):
        self._port = port
        self.name = name or str(getattr(port, "port", "") or getattr(port, "name", "") or "bridge")
        self._close_port = close_port
        self._send_lock = threading.Lock()
        self._seq = 0
        self._decoder = P.PacketDecoder()
        self._frames = _Dispatcher()
        self._events = _Dispatcher()
        self.events: queue.Queue = queue.Queue(event_queue_size)   # every bridge event (bounded)
        self.events_dropped = 0
        self.stats = TransportStats()
        self._last_robot_seq: int | None = None
        self._closed = threading.Event()
        self._error: BaseException | None = None
        self._thread: threading.Thread | None = None
        self._fd = self._nonblocking_fd(port)

    # -- lifecycle -------------------------------------------------------
    @classmethod
    def open(cls, port: str | None = None, *, baudrate: int = P.SERIAL_BAUD) -> "BridgeConnection":
        """Opens (auto-detecting if needed) a bridge port and starts the reader."""
        url = detect_port(port)
        conn = cls(open_port(url, baudrate), name=url)
        conn.start()
        return conn

    @staticmethod
    def _nonblocking_fd(port: Any) -> int | None:
        if getattr(port, "timeout", None) != 0:
            return None
        try:
            return int(port.fileno())
        except Exception:
            return None

    def start(self) -> "BridgeConnection":
        if self._thread is None:
            self._thread = threading.Thread(target=self._reader, name=f"hoplink-reader {self.name}", daemon=True)
            self._thread.start()
        return self

    @property
    def closed(self) -> bool:
        return self._closed.is_set()

    @property
    def error(self) -> BaseException | None:
        return self._error

    def close(self) -> None:
        if self._closed.is_set():
            return
        self._closed.set()
        if self._close_port:
            try:
                self._port.close()
            except Exception:
                pass
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=2)
        exc = LinkClosed(f"connection to {self.name} closed")
        self._frames.fail_all(exc)
        self._events.fail_all(exc)

    def __enter__(self) -> "BridgeConnection":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.close()

    # -- receive ---------------------------------------------------------
    def _read_some(self) -> bytes:
        if self._fd is not None:
            ready, _, _ = select.select([self._fd], [], [], 0.05)
            if not ready:
                return b""
            return self._port.read(65536)
        waiting = self._port.in_waiting
        return self._port.read(waiting if waiting > 0 else 1)

    def _reader(self) -> None:
        try:
            while not self._closed.is_set():
                data = self._read_some()
                if not data:
                    if self._fd is None and getattr(self._port, "timeout", 1) == 0:
                        time.sleep(0.002)
                    continue
                self.stats.rx_bytes += len(data)
                errors_before = self._decoder.errors
                for chan, body in self._decoder.feed(data):
                    self._handle_packet(chan, body)
                self.stats.rx_bad_packets += self._decoder.errors - errors_before
        except Exception as exc:  # port closed, socket EOF, USB unplugged
            if not self._closed.is_set():
                self._error = exc
                log.debug("bridge reader stopped: %s", exc)
        finally:
            if not self._closed.is_set():
                self._closed.set()
                failure = LinkClosed(f"connection to {self.name} lost: {self._error}")
                self._frames.fail_all(failure)
                self._events.fail_all(failure)
                self._events.dispatch({"evt": "_closed", "msg": str(self._error)})

    def _handle_packet(self, chan: int, body: bytes) -> None:
        if chan == P.CHAN_LINK:
            try:
                frame = P.Frame.decode(body)
            except ValueError:
                self.stats.rx_bad_frames += 1
                return
            self.stats.rx_frames += 1
            if self._last_robot_seq is not None:
                self.stats.robot_seq_gaps += (frame.seq - self._last_robot_seq - 1) & 0xFF
            self._last_robot_seq = frame.seq
            self._frames.dispatch(frame)
        elif chan == P.CHAN_BRIDGE:
            try:
                event = json.loads(body.decode("utf-8"))
                if not isinstance(event, dict):
                    raise ValueError("not an object")
            except (UnicodeDecodeError, ValueError):
                self.stats.rx_bad_json += 1
                return
            self.stats.rx_events += 1
            if event.get("evt") in ("connected", "disconnected"):
                self._last_robot_seq = None   # robot seq restarts meaningfully per connection
            try:
                self.events.put_nowait(event)
            except queue.Full:
                self.events_dropped += 1
                try:
                    self.events.get_nowait()
                    self.events.put_nowait(event)
                except (queue.Empty, queue.Full):
                    pass
            self._events.dispatch(event)
            if event.get("evt") == "disconnected":
                self._frames.fail_all(LinkDisconnected(f"robot BLE link dropped: {event.get('reason', 'unknown')}"),
                                      only=lambda s: not getattr(s, "survive_disconnect", False))
        else:
            self.stats.rx_bad_frames += 1

    # -- listeners / subscriptions --------------------------------------
    def add_frame_listener(self, fn: Callable[[P.Frame], None]) -> None:
        self._frames.add_listener(fn)

    def remove_frame_listener(self, fn: Callable[[P.Frame], None]) -> None:
        self._frames.remove_listener(fn)

    def add_event_listener(self, fn: Callable[[dict], None]) -> None:
        self._events.add_listener(fn)

    def remove_event_listener(self, fn: Callable[[dict], None]) -> None:
        self._events.remove_listener(fn)

    def subscribe_frames(self, predicate: Callable[[P.Frame], bool], *, maxsize: int = 0,
                         survive_disconnect: bool = False) -> Subscription:
        sub = self._frames.subscribe(predicate, maxsize)
        sub.survive_disconnect = survive_disconnect  # type: ignore[attr-defined]
        if self._closed.is_set():
            sub.fail(LinkClosed(f"connection to {self.name} closed"))
        return sub

    def subscribe_events(self, predicate: Callable[[dict], bool], *, maxsize: int = 0) -> Subscription:
        sub = self._events.subscribe(predicate, maxsize)
        if self._closed.is_set():
            sub.fail(LinkClosed(f"connection to {self.name} closed"))
        return sub

    # -- send ------------------------------------------------------------
    def _write(self, data: bytes) -> None:
        if self._closed.is_set():
            raise LinkClosed(f"connection to {self.name} closed")
        try:
            self._port.write(data)
        except Exception as exc:
            raise LinkClosed(f"write to {self.name} failed: {exc}") from exc
        self.stats.tx_bytes += len(data)

    def send_frame(self, type_: int, payload: bytes = b"", *,
                   prepare: Callable[[int], None] | None = None) -> int:
        """Sends one link frame and returns its sequence number.

        `prepare(seq)` runs under the send lock before the bytes leave, so a
        reply matcher can learn the seq without racing the reader thread.
        Host seq runs 1..255 and skips 0, which the bridge's STOP Disarm uses.
        """
        with self._send_lock:
            self._seq = self._seq % 255 + 1
            seq = self._seq
            packet = P.encode_packet(P.CHAN_LINK, P.Frame(int(type_), seq, bytes(payload)).encode())
            if prepare is not None:
                prepare(seq)
            self._write(packet)
            self.stats.tx_frames += 1
            return seq

    def send_message(self, msg: P.Message, **kw: Any) -> int:
        return self.send_frame(msg.TYPE, msg.pack(), **kw)

    def send_bridge(self, cmd: dict) -> None:
        body = json.dumps(cmd, separators=(",", ":")).encode("utf-8")
        if len(body) > P.MAX_BRIDGE_JSON:
            raise ValueError("bridge command too long")
        with self._send_lock:
            self._write(P.encode_packet(P.CHAN_BRIDGE, body))
            self.stats.tx_commands += 1

    def bridge_command(self, cmd: dict, expect_evt: str | Iterable[str] | None, timeout: float = 3.0,
                       *, fail_on_error: bool = True) -> dict | None:
        """Sends a bridge command and waits for the first matching event.

        `expect_evt` may be one name or several; None sends without waiting.
        A bridge ``{"evt":"error"}`` raises BridgeError when `fail_on_error`.
        """
        if expect_evt is None:
            self.send_bridge(cmd)
            return None
        names = {expect_evt} if isinstance(expect_evt, str) else set(expect_evt)
        wanted = names | ({"error"} if fail_on_error else set())
        with self.subscribe_events(lambda e: e.get("evt") in wanted or e.get("evt") == "_closed") as sub:
            self.send_bridge(cmd)
            event = sub.get(timeout, what=f"bridge {'/'.join(sorted(names))} event")
        if event.get("evt") == "_closed":
            raise LinkClosed(f"connection to {self.name} lost")
        if event.get("evt") == "error" and "error" not in names:
            raise BridgeError(f"bridge error for {cmd.get('cmd')}: {event.get('msg', event)}")
        return event

    def wait_event(self, names: str | Iterable[str], timeout: float) -> dict:
        """Waits for the next bridge event with one of `names` (subscribe first to avoid races)."""
        wanted = {names} if isinstance(names, str) else set(names)
        with self.subscribe_events(lambda e: e.get("evt") in wanted) as sub:
            return sub.get(timeout, what=f"bridge {'/'.join(sorted(wanted))} event")
