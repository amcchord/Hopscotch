"""Host link tools (hoptools.link, ./hop) without hardware.

Pure unit tests cover packet transport, saved-run verification, the Wi-Fi
/api/log.bin downloader (local http.server on 127.0.0.1) and build packaging.
Emulator tests build tests/link_emulator.cpp into output/ (skipped without a
C++ compiler) and drive the real firmware LinkSession + RC arbiter over TCP.
No serial ports are opened and no robot or LAN address is contacted.
"""
from __future__ import annotations

import filecmp
import hashlib
import json
import logging
import os
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from hoptools.link import protocol as P  # noqa: E402
from hoptools.link import logfile, wifi  # noqa: E402
from hoptools.link.client import RobotLink, TelemetryQueue  # noqa: E402
from hoptools.link.errors import (AuthError, ControlDenied, ControlRevoked, ImageError, LinkClosed,  # noqa: E402
                                  LinkDisconnected, LinkTimeout, LogIntegrityError, OtaError, RobotRefused)
from hoptools.link.rc import MAX_PULSE_S, VirtualTransmitter, axis_raw, macro_raw, switch_raw  # noqa: E402
from hoptools.link.transport import BridgeConnection  # noqa: E402

TOKEN = "test-token"
logging.getLogger("hoptools").setLevel(logging.ERROR)   # expected "control lost" warnings


# ---------------------------------------------------------------------------
# fixtures
# ---------------------------------------------------------------------------
def decode_basic(raw: bytes) -> dict:
    """Test-local BalanceSample decoder: u32 t_ms @0, u8 state @18, f32 roll @24."""
    return dict(t_ms=struct.unpack_from("<I", raw, 0)[0], state=raw[18], roll=struct.unpack_from("<f", raw, 24)[0])


def make_bal(samples: int = 40, schema: int = 13) -> bytes:
    body = bytearray()
    for i in range(samples):
        s = bytearray(240)
        struct.pack_into("<I", s, 0, 20 * i)
        s[18] = 2
        struct.pack_into("<f", s, 24, 90.0 + 0.01 * i)
        body += s
    header = bytearray(388)
    struct.pack_into("<IHHHHIIII", header, 0, logfile.BAL2_MAGIC, schema, 388, 240, 7, samples, 1000, 2000,
                     logfile.fnv1a32(bytes(body)))
    return bytes(header + body)


def esp_image(size: int, seed: int = 1) -> bytes:
    """Synthetic application image that passes robot_wifi.application_identity."""
    body = bytearray(hashlib.sha256(str(seed).encode()).digest() * ((size - 32) // 32 + 1))[: size - 32]
    body[0], body[23] = 0xE9, 1
    return bytes(body) + hashlib.sha256(body).digest()


class FakePort:
    """In-memory pyserial stand-in: feed() bytes to the host, capture writes."""

    def __init__(self, on_write=None):
        self.timeout = 0.02
        self._rx = bytearray()
        self._cond = threading.Condition()
        self.written = bytearray()
        self.closed = False
        self.on_write = on_write

    @property
    def in_waiting(self) -> int:
        with self._cond:
            return len(self._rx)

    def read(self, size: int = 1) -> bytes:
        with self._cond:
            if not self._rx and not self.closed:
                self._cond.wait(self.timeout)
            if self.closed and not self._rx:
                raise OSError("device disconnected")
            data = bytes(self._rx[:size])
            del self._rx[:size]
            return data

    def write(self, data: bytes) -> int:
        self.written += data
        if self.on_write:
            self.on_write(bytes(data))
        return len(data)

    def feed(self, data: bytes) -> None:
        with self._cond:
            self._rx += data
            self._cond.notify_all()

    def close(self) -> None:
        with self._cond:
            self.closed = True
            self._cond.notify_all()


def robot_packet(type_: int, seq: int, payload: bytes = b"") -> bytes:
    return P.encode_packet(P.CHAN_LINK, P.Frame(type_, seq, payload).encode())


def bridge_packet(event: dict) -> bytes:
    return P.encode_packet(P.CHAN_BRIDGE, json.dumps(event).encode())


def wait_until(predicate, timeout: float = 2.0, interval: float = 0.01):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(interval)
    return predicate()


# ---------------------------------------------------------------------------
# pure unit tests
# ---------------------------------------------------------------------------
class TransportTests(unittest.TestCase):
    def setUp(self):
        self.port = FakePort()
        self.conn = BridgeConnection(self.port, name="fake").start()
        self.addCleanup(self.conn.close)

    def test_split_packets_corruption_and_dispatch(self):
        frames, events = [], []
        self.conn.add_frame_listener(frames.append)
        self.conn.add_event_listener(events.append)
        wire = (robot_packet(P.Type.PONG, 7, P.Pong(1, 2, 3).pack()) + b"\x00\x00"
                + bridge_packet({"evt": "log", "msg": "hi"}))
        bad = bytearray(robot_packet(P.Type.PONG, 8, P.Pong(1, 2, 3).pack()))
        bad[3] ^= 0x55                                      # CRC failure
        for b in wire + bytes(bad) + robot_packet(P.Type.TEXT, 10, b"diag"):
            self.port.feed(bytes([b]))                       # worst case: one byte per read
        self.assertTrue(wait_until(lambda: len(frames) == 2 and len(events) == 1))
        self.assertEqual([f.type for f in frames], [P.Type.PONG, P.Type.TEXT])
        self.assertEqual(P.Pong.unpack(frames[0].payload).robot_ms, 3)
        self.assertEqual(events[0], {"evt": "log", "msg": "hi"})
        self.assertEqual(self.conn.stats.rx_bad_packets, 1)
        self.assertEqual(self.conn.stats.robot_seq_gaps, 2)  # seq 8 (corrupt) and 9 never arrived

    def test_send_frame_sequence_skips_zero_and_is_decodable(self):
        seqs = [self.conn.send_frame(P.Type.PING, P.Ping(i, i).pack()) for i in range(300)]
        self.assertNotIn(0, seqs)
        self.assertEqual(seqs[:2], [1, 2])
        self.assertEqual(seqs[254:256], [255, 1])
        decoded = [P.Frame.decode(body) for chan, body in P.PacketDecoder().feed(bytes(self.port.written))]
        self.assertEqual([f.seq for f in decoded], seqs)
        self.assertEqual(P.Ping.unpack(decoded[-1].payload).token, 299)

    def test_bridge_command_waits_for_matching_event_and_raises_on_error(self):
        def respond(data: bytes):
            for chan, body in P.PacketDecoder().feed(data):
                cmd = json.loads(body)
                if cmd["cmd"] == "status":
                    self.port.feed(bridge_packet({"evt": "log", "msg": "noise"}))
                    self.port.feed(bridge_packet({"evt": "status", "state": "connected"}))
                else:
                    self.port.feed(bridge_packet({"evt": "error", "msg": "unknown command"}))
        self.port.on_write = respond
        self.assertEqual(self.conn.bridge_command({"cmd": "status"}, "status", 1.0)["state"], "connected")
        from hoptools.link.errors import BridgeError
        with self.assertRaisesRegex(BridgeError, "unknown command"):
            self.conn.bridge_command({"cmd": "bogus"}, "status", 1.0)
        with self.assertRaises(LinkTimeout):
            self.conn.bridge_command({"cmd": "status"}, "never", 0.1, fail_on_error=False)

    def test_port_loss_fails_waiters(self):
        sub = self.conn.subscribe_frames(lambda f: True)
        self.port.close()
        with self.assertRaises(LinkClosed):
            sub.get(2.0)
        self.assertTrue(wait_until(lambda: self.conn.closed))
        with self.assertRaises(LinkClosed):
            self.conn.send_frame(P.Type.PING)

    def test_disconnect_event_fails_pending_requests(self):
        link = RobotLink(self.conn)
        threading.Timer(0.05, lambda: self.port.feed(bridge_packet({"evt": "disconnected", "reason": "x"}))).start()
        from hoptools.link.errors import LinkDisconnected
        with self.assertRaises(LinkDisconnected):
            link.status(timeout=2.0)
        self.assertFalse(link.ble_connected)

    def test_live_sample_gap_and_restart_accounting(self):
        link = RobotLink(self.conn)
        raw = bytes(240)
        seq = 0
        def send(type_, payload):
            nonlocal seq
            seq += 1
            self.port.feed(robot_packet(type_, seq, payload))
        for i in (0, 1, 2, 5, 6):                            # 3 and 4 dropped
            send(P.Type.LIVE_SAMPLE, struct.pack("<H", i) + raw)
        send(P.Type.RUN_EVENT, P.RunEvent(kind=P.RunEventKind.STARTED, run_id=2).pack())
        for i in (0, 1):                                     # restart is not a gap
            send(P.Type.LIVE_SAMPLE, struct.pack("<H", i) + raw)
        self.assertTrue(wait_until(lambda: link.stats.live_received == 7))
        self.assertEqual((link.stats.live_gaps, link.stats.live_gap_events), (2, 1))
        self.assertEqual([s.index for s in link.live.drain()], [0, 1, 2, 5, 6, 0, 1])
        self.assertEqual(link.events.get(1).run_id, 2)

    def test_request_result_matching_and_refusal(self):
        link = RobotLink(self.conn)

        def respond(data: bytes):
            for chan, body in P.PacketDecoder().feed(data):
                f = P.Frame.decode(body)
                # An unrelated Result (wrong seq) must be ignored; the matching one raises.
                self.port.feed(robot_packet(P.Type.RESULT, 1, P.Result(f.type, (f.seq + 1) & 0xFF, 0).pack()))
                self.port.feed(robot_packet(P.Type.RESULT, 2, P.Result(f.type, f.seq, P.Code.NOT_ALLOWED, "busy").pack()))
        self.port.on_write = respond
        with self.assertRaises(RobotRefused) as ctx:
            link.note("x")
        self.assertEqual((ctx.exception.code, ctx.exception.text), (P.Code.NOT_ALLOWED, "busy"))


class HelperTests(unittest.TestCase):
    def test_channel_scaling(self):
        self.assertEqual([axis_raw(v) for v in (-1, -2, 0, 0.5, 1, 9)], [172, 172, 992, 1402, 1811, 1811])
        self.assertEqual([switch_raw(v) for v in (True, False, None, "mid", "HIGH")], [1811, 172, 172, 992, 1811])
        with self.assertRaises(ValueError):
            switch_raw("up")

    def test_telemetry_queue_bounded_drop_oldest(self):
        q: TelemetryQueue[int] = TelemetryQueue(3)
        seen = []
        q.add_callback(seen.append)
        for i in range(5):
            q.put(i)
        self.assertEqual((q.dropped, q.received, seen), (2, 5, [0, 1, 2, 3, 4]))
        self.assertEqual(list(q.iter(idle_timeout=0.01)), [2, 3, 4])
        self.assertIsNone(q.get(0.01))

    def test_bal_verification(self):
        data = make_bal()
        summary = logfile.verify_bal(data, expected_size=len(data), expected_crc=logfile.crc32(data))
        self.assertEqual((summary.sample_count, summary.schema, summary.checksum_verified), (40, 13, True))
        bad_sample = bytearray(data)
        bad_sample[500] ^= 1
        cases = {
            "size mismatch": dict(data=data, expected_size=len(data) + 1),
            "CRC-32 mismatch": dict(data=data, expected_crc=logfile.crc32(data) ^ 1),
            "not a BAL2": dict(data=b"XXXX" + data[4:]),
            "sample checksum": dict(data=bytes(bad_sample)),
            "describes": dict(data=data[:-240]),
            "too short": dict(data=data[:10]),
        }
        for message, kw in cases.items():
            with self.subTest(message), self.assertRaisesRegex(LogIntegrityError, message):
                logfile.verify_bal(kw.pop("data"), **kw)

    def test_save_is_atomic_and_never_overwrites(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "run.bal"
            logfile.save_bal(b"one", path)
            with self.assertRaises(FileExistsError):
                logfile.save_bal(b"two", path)
            self.assertEqual(path.read_bytes(), b"one")
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()), ["run.bal"])   # no partial files
            first = logfile.default_log_path("ble", Path(d))
            first.write_bytes(b"x")
            self.assertNotEqual(logfile.default_log_path("ble", Path(d)), first)

    def test_package_build_manifest_is_robot_wifi_compatible(self):
        from hoptools import firmware as fw
        rw = wifi.load_robot_wifi()
        with tempfile.TemporaryDirectory() as d:
            image = Path(d) / "firmware.bin"
            image.write_bytes(esp_image(4096))
            log = ("RAM:   [=         ]  15.4% (used 50448 bytes from 327680 bytes)\n"
                   "Flash: [====      ]  33.9% (used 1134229 bytes from 3342336 bytes)\n")
            package = fw.package_build(image, out_root=Path(d) / "out", build_log=log)
            manifest = json.loads((package / "manifest.json").read_text())
            self.assertEqual(rw.application_identity((package / "firmware.bin").read_bytes(), manifest)["application_bytes"], 4096)
            self.assertEqual(manifest["flash_used_bytes"], 1134229)
            self.assertEqual((manifest["static_ram_bytes"], manifest["flash_capacity_bytes"]), (50448, 3342336))
            self.assertIn("source_commit", manifest)
            self.assertTrue(package.name.startswith(manifest["source_short"] or "unknown"))
            self.assertEqual(fw.package_build(image, out_root=Path(d) / "out"), package)   # idempotent
            self.assertEqual(fw.newest_package(Path(d) / "out"), package)
            image.write_bytes(b"\x00" * 2048)
            with self.assertRaises(ImageError):
                fw.package_build(image, out_root=Path(d) / "out")


def serve_log_bin(status=200, body=b"", headers=None):
    """Local stand-in for the robot's GET /api/log.bin; returns (base_url, seen, stop)."""
    seen = {}

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            seen["auth"] = self.headers.get("Authorization")
            seen["path"] = self.path
            code = status if seen["auth"] == "Bearer " + TOKEN else 401
            self.send_response(code)
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            payload = body if code == 200 else b"refused"
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def stop():
        server.shutdown()
        server.server_close()
    return f"http://127.0.0.1:{server.server_address[1]}", seen, stop


def log_headers(data: bytes) -> dict:
    return {"X-Log-CRC32": f"{logfile.crc32(data):08x}", "X-Log-Size": str(len(data))}


class WifiLogBinTests(unittest.TestCase):
    def serve(self, status=200, body=b"", headers=None):
        host, seen, stop = serve_log_bin(status, body, headers)
        self.addCleanup(stop)
        return host, seen

    def good_headers(self, data):
        return log_headers(data)

    def test_download_verifies_and_saves(self):
        data = make_bal(60)
        host, seen = self.serve(body=data, headers=self.good_headers(data))
        with tempfile.TemporaryDirectory() as d:
            path = wifi.download_log_bin(host, Path(d) / "run.bal", token=TOKEN)
            self.assertEqual(path.read_bytes(), data)
            self.assertEqual((seen["path"], seen["auth"]), ("/api/log.bin", "Bearer " + TOKEN))
            self.assertEqual(wifi.last_info["sample_count"], 60)
            with self.assertRaises(FileExistsError):
                wifi.download_log_bin(host, path, token=TOKEN)
            with self.assertRaises(wifi.WifiLogError) as ctx:
                wifi.download_log_bin(host, Path(d) / "other.bal", token="wrong")
            self.assertEqual(ctx.exception.status, 401)

    def test_corrupt_or_unlabelled_downloads_are_not_saved(self):
        data = make_bal(10)
        bad = self.good_headers(data)
        bad["X-Log-CRC32"] = f"{logfile.crc32(data) ^ 1:08x}"
        for headers, message in ((bad, "CRC-32"), ({}, "X-Log-Size")):
            host, _ = self.serve(body=data, headers=headers)
            with self.subTest(message), tempfile.TemporaryDirectory() as d:
                with self.assertRaisesRegex(LogIntegrityError, message):
                    wifi.download_log_bin(host, Path(d) / "run.bal", token=TOKEN)
                self.assertEqual(list(Path(d).iterdir()), [])

    def test_robot_refusals_map_to_typed_errors(self):
        for status, text in ((409, "disarmed"), (429, "already active"), (404, "no saved run")):
            host, _ = self.serve(status=status)
            with self.subTest(status), tempfile.TemporaryDirectory() as d:
                with self.assertRaisesRegex(wifi.WifiLogError, text) as ctx:
                    wifi.download_log_bin(host, Path(d) / "run.bal", token=TOKEN)
                self.assertEqual(ctx.exception.status, status)


# ---------------------------------------------------------------------------
# emulator tests
# ---------------------------------------------------------------------------
_EMULATOR: Path | None = None
_EMULATOR_ERROR = ""


def setUpModule():
    global _EMULATOR, _EMULATOR_ERROR
    from hoptools.link import emulator
    if emulator.compiler() is None:
        _EMULATOR_ERROR = "no C++ compiler"
        return
    try:
        _EMULATOR = emulator.build()
    except RuntimeError as exc:
        _EMULATOR_ERROR = str(exc)


class EmulatorCase(unittest.TestCase):
    EMULATOR_ARGS: dict = {}

    @classmethod
    def setUpClass(cls):
        if _EMULATOR is None:
            raise unittest.SkipTest(f"link emulator unavailable: {_EMULATOR_ERROR}")
        from hoptools.link.emulator import Emulator
        cls.emu = Emulator(binary=_EMULATOR, token=TOKEN, **cls.EMULATOR_ARGS).start()

    @classmethod
    def tearDownClass(cls):
        emu = getattr(cls, "emu", None)
        if emu is not None:
            emu.stop()

    def open(self, token: str | None = TOKEN, authenticate: bool = True) -> RobotLink:
        link = RobotLink(self.emu.url, token=token)
        self.addCleanup(link.close)
        link.connect(authenticate=authenticate, timeout=5)
        return link

    def fresh_session(self, link: RobotLink) -> None:
        """Forces a new (unauthenticated) BLE session, as after a robot reconnect."""
        try:
            link.conn.bridge_command({"cmd": "disconnect"}, "disconnected", timeout=1)
        except LinkTimeout:
            pass
        link.ensure_ble(5)
        link.say_hello()

    def sim(self, link: RobotLink, **values: int) -> None:
        link.conn.bridge_command({"cmd": "sim", **values}, "log", timeout=2)

    def wait_rc(self, link: RobotLink, reason: P.RcReason, timeout: float) -> tuple[P.RcState, float]:
        start = time.monotonic()
        while True:
            remaining = timeout - (time.monotonic() - start)
            state = link.rc_states.get(max(remaining, 0))
            if state is None:
                self.fail(f"no RcState {reason.name} within {timeout} s")
            if state.reason == reason:
                return state, time.monotonic() - start

    def assertDisarmed(self, link: RobotLink):
        status = link.wait_status(lambda s: not s.flags & (P.StatusFlag.DRIVE_ARMED | P.StatusFlag.ARM_ARMED),
                                  1.0, what="disarm")
        self.assertEqual(status.balance_state, 0)
        return status


class EmulatorSessionTests(EmulatorCase):
    def test_connect_authenticates_and_reports_identity(self):
        link = self.open()
        self.assertTrue(link.authenticated)
        self.assertEqual(link.hello.protocol_version, P.PROTOCOL_VERSION)
        self.assertEqual(link.hello.telemetry_schema, 14)
        self.assertIn(link.hello.slot, ("app0", "app1"))
        self.assertTrue(link.hello.capabilities & P.Capability.RC_CONTROL)
        self.assertEqual(link.hello.channels()["arms_arm"], 8)
        self.assertEqual(link.bridge_info["evt"], "hello")

    def test_wrong_token_is_rejected(self):
        with self.assertRaisesRegex(AuthError, "rejected"):
            self.open(token="not-the-token")

    def test_status_decode_and_ping(self):
        link = self.open()
        status = link.status()
        d = status.to_dict()
        self.assertIn("maintenance_allowed", d["flag_names"])
        self.assertIn("authenticated", d["flag_names"])
        self.assertEqual([m["id"] for m in d["motors"]], [10, 20, 30, 40, 1, 2])
        self.assertAlmostEqual(status.voltage, 24.1, places=3)
        self.assertEqual(d["balance_state_name"], "idle")
        pings = [link.ping() for _ in range(3)]
        self.assertTrue(all(0 < p["rtt_ms"] < 500 for p in pings))
        self.assertGreaterEqual(pings[-1]["robot_ms"], pings[0]["robot_ms"])

    def test_unauthenticated_access_is_refused_except_safe_requests(self):
        link = self.open(token=None, authenticate=False)
        self.fresh_session(link)
        self.assertFalse(link.authenticated)
        self.assertFalse(link.status().has(P.StatusFlag.AUTHENTICATED))    # status is open
        link.ping()
        link.disarm()                                                       # stopping is always allowed
        with self.assertRaises(RobotRefused) as ctx:
            link._result(P.Type.MARKER)
        self.assertEqual(ctx.exception.code, P.Code.UNAUTHORIZED)
        with self.assertRaises(RobotRefused) as ctx:
            link.request(P.Type.LOG_INFO_REQ, expect=(P.Type.LOG_INFO,))
        self.assertEqual(ctx.exception.code, P.Code.UNAUTHORIZED)
        self.assertEqual(link.rc_take().reason, P.RcReason.DENIED_UNAUTHORIZED)
        with self.assertRaises(AuthError):
            link.download_log(Path(tempfile.gettempdir()) / "never-written.bal")

    def test_reconnect_after_ble_drop_restores_session(self):
        link = self.open()
        link.stream(status_hz=10)
        link.conn.bridge_command({"cmd": "disconnect"}, "disconnected", timeout=2)
        self.assertFalse(link.authenticated or link.ble_connected)
        with self.assertRaises(LinkDisconnected):
            link.status()                                  # fails fast instead of timing out
        hello = link.reconnect(timeout=5)
        self.assertTrue(link.authenticated and link.ble_connected)
        self.assertEqual(hello.protocol_version, P.PROTOCOL_VERSION)
        link.statuses.clear()
        self.assertIsNotNone(link.statuses.get(1.0))       # streaming restored

    def test_cli_status_json(self):
        env = dict(os.environ, HOPSCOTCH_API_TOKEN=TOKEN)
        proc = subprocess.run([sys.executable, str(REPO / "hop"), "link", "status", "--port", self.emu.url, "--json"],
                              capture_output=True, text=True, timeout=30, env=env)
        self.assertEqual(proc.returncode, 0, proc.stderr)
        data = json.loads(proc.stdout)
        self.assertTrue(data["ok"] and data["authenticated"])
        self.assertEqual(data["robot"]["telemetry_schema"], 14)
        self.assertEqual(data["status"]["balance_state_name"], "idle")
        proc = subprocess.run([sys.executable, str(REPO / "hop"), "link", "marker", "--port", self.emu.url, "--json"],
                              capture_output=True, text=True, timeout=30, env=env)
        self.assertEqual(proc.returncode, 1)
        self.assertEqual(json.loads(proc.stdout)["type"], "RobotRefused")


class EmulatorControlTests(EmulatorCase):
    """Sequential RC scenarios; each leaves the robot disarmed with control released."""

    def setUp(self):
        self.link = self.open()
        self.link.rc_states.clear()

    def transmitter(self) -> VirtualTransmitter:
        tx = VirtualTransmitter(self.link)
        self.addCleanup(tx.stop)
        return tx

    def test_01_take_control_denials(self):
        link = self.link
        self.assertEqual(link.rc_take().reason, P.RcReason.DENIED_NO_FRAME)
        tx = self.transmitter()
        tx.set(drive_arm=True, arms_arm=True)
        with self.assertRaises(ControlDenied) as ctx:
            tx.take_control(lower_switches=False)
        self.assertEqual(ctx.exception.reason_name, "denied_switches_high")
        self.sim(link, radio_link=1, radio_drive=0, radio_arms=1)
        try:
            with self.assertRaises(ControlDenied) as ctx:
                tx.take_control()
            self.assertEqual(ctx.exception.reason, P.RcReason.DENIED_RADIO_ARMED)
        finally:
            self.sim(link, radio_link=0, radio_arms=0)
        self.assertFalse(tx.in_control)

    def test_02_stand_up_with_live_samples_marker_drive_and_lower(self):
        link = self.link
        link.stream(status_hz=0, live=True)
        with VirtualTransmitter(link) as tx:
            state = tx.take_control()
            self.assertEqual((state.source, state.reason), (P.RcSource.LINK, P.RcReason.GRANTED))
            status = tx.arm()
            self.assertTrue(status.has(P.StatusFlag.DRIVE_ARMED) and status.has(P.StatusFlag.ARM_ARMED))
            self.assertEqual(status.rc_source, P.RcSource.LINK)
            link.live.clear()
            link.events.clear()
            self.assertEqual(tx.stand_up().balance_state, 2)
            first = link.live.get(1.0)
            self.assertIsNotNone(first)
            self.assertIsNotNone(tx.mark())
            tx.drive(0.15, -0.1)
            self.assertEqual(tx.channels()[1], axis_raw(0.15))
            time.sleep(0.2)
            tx.drive(0, 0)
            self.assertEqual(tx.lower().balance_state, 0)
            samples = [first] + link.live.drain()
            indices = [s.index for s in samples]
            self.assertGreater(len(samples), 50)
            self.assertEqual(indices, list(range(indices[0], indices[0] + len(indices))))  # increasing, no gaps
            basic = [decode_basic(s.raw) for s in samples]
            self.assertTrue(all(b["state"] in (1, 2, 4) for b in basic))
            self.assertEqual([b["t_ms"] for b in basic], sorted(b["t_ms"] for b in basic))
            full = samples[-1].decode()
            self.assertEqual((full["t_ms"], full["state"]), (basic[-1]["t_ms"], basic[-1]["state"]))
            self.assertAlmostEqual(full["roll"], basic[-1]["roll"], places=4)
            kinds = [P.RunEventKind(e.kind) for e in link.events.drain()]
            self.assertEqual(kinds, [P.RunEventKind.STARTED, P.RunEventKind.MARKER, P.RunEventKind.ENDED,
                                     P.RunEventKind.LOG_SAVED])
            self.assertEqual(link.stats.live_gaps, 0)
            with self.assertRaisesRegex(RobotRefused, "balancing"):
                link.marker()
            tx.disarm()
        self.assertFalse(tx.running)
        self.assertDisarmed(link)

    def test_03_radio_override_revokes_and_disarms(self):
        link = self.link
        self.sim(link, radio_link=1, radio_drive=0, radio_arms=0)
        try:
            tx = self.transmitter()
            tx.take_control()
            tx.arm()
            link.rc_states.clear()
            self.sim(link, radio_arms=1)                    # operator flicks the GX12 arm switch
            state, _ = self.wait_rc(link, P.RcReason.REVOKED_RADIO_OVERRIDE, 1.0)
            self.assertEqual(state.source, P.RcSource.RADIO)
            self.assertTrue(wait_until(lambda: not tx.in_control, 0.5))
            self.assertEqual(tx.get("arms_arm"), switch_raw(False))     # transmitter fell back to safe switches
            status = self.assertDisarmed(link)
            self.assertEqual(status.rc_source, P.RcSource.RADIO)
            with self.assertRaises(ControlRevoked) as ctx:
                tx.arm()
            self.assertEqual(ctx.exception.reason_name, "revoked_radio_override")
        finally:
            self.sim(link, radio_link=0, radio_arms=0)

    def test_04_heartbeat_loss_fails_safe_then_revokes(self):
        link = self.link
        tx = self.transmitter()
        tx.take_control()
        tx.arm()
        link.rc_states.clear()
        stopped = time.monotonic()
        tx.stop(release=False)                              # agent process "hangs": no more frames
        down = link.wait_status(lambda s: not s.has(P.StatusFlag.RC_LINK_UP), 1.0, interval=0.02)
        self.assertLess(time.monotonic() - stopped, 0.8)
        self.assertEqual(down.rc_source, P.RcSource.LINK)
        state, _ = self.wait_rc(link, P.RcReason.REVOKED_TIMEOUT, 1.5)
        self.assertLess(time.monotonic() - stopped, 1.5)
        self.assertEqual(state.source, P.RcSource.RADIO)
        self.assertDisarmed(link)

    def test_05_link_disarm_revokes_control(self):
        link = self.link
        tx = self.transmitter()
        tx.take_control()
        tx.arm()
        link.rc_states.clear()
        link.disarm()
        self.wait_rc(link, P.RcReason.REVOKED_DISARM, 1.0)
        self.assertDisarmed(link)
        self.assertTrue(wait_until(lambda: not tx.in_control, 0.5))

    def test_06_exception_in_agent_code_stops_frames_and_disarms(self):
        link = self.link
        with self.assertRaises(ZeroDivisionError):
            with VirtualTransmitter(link) as tx:
                tx.take_control()
                tx.arm()
                1 / 0
        self.assertFalse(tx.running)
        sent = tx.frames_sent
        time.sleep(0.1)
        self.assertEqual(tx.frames_sent, sent)
        status = self.assertDisarmed(link)
        self.assertEqual(status.rc_source, P.RcSource.RADIO)
        with self.assertRaises(Exception):
            tx.start()                                       # a stopped transmitter cannot restart

    def test_07_execute_is_never_held(self):
        tx = self.transmitter()
        tx.start()
        tx.set(execute=True)
        self.assertTrue(wait_until(lambda: tx.get("execute") == switch_raw(False), MAX_PULSE_S + 0.5))
        self.assertEqual(tx.forced_low, 1)
        with self.assertRaises(ControlDenied):
            tx.pulse("execute")                              # pulses need control


class PostureControlTests(EmulatorCase):
    """GX12 posture scheme over the link: SA master, SD stand/lay, CH3 macro buttons.

    The emulator runs the real src/posture.h state machine; motion is simulated.
    """

    def setUp(self):
        self.link = self.open()
        self.link.rc_states.clear()

    def test_macro_levels_match_firmware_encoding(self):
        # src/macros.h encodeMask(): idle -90 %, button k adds 4 * 2^(k-1) %.
        self.assertEqual([macro_raw(k) for k in range(7)], [255, 287, 320, 386, 517, 779, 1303])

    def test_01_capability_and_master_arming(self):
        self.assertTrue(self.link.hello.capabilities & P.Capability.POSTURE)
        with VirtualTransmitter(self.link) as tx:
            self.assertTrue(tx.posture)
            tx.take_control()
            self.assertEqual(tx.channels()[2], macro_raw(0))          # safe = macro idle level
            status = tx.arm(drive=False, arms=True)                    # master arms both anyway
            self.assertTrue(status.has(P.StatusFlag.DRIVE_ARMED) and status.has(P.StatusFlag.ARM_ARMED))
            self.assertTrue(wait_until(lambda: self.link.status().posture_name == "ready", 1.0))
            tx.set(master_arm=False)                                   # SA down: everything off at once
            status = self.assertDisarmed(self.link)
            self.assertEqual(status.posture_name, "off")

    def test_02_stand_and_lay_with_sd(self):
        link = self.link
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            status = tx.stand_up()
            self.assertEqual((status.balance_state, status.posture_name), (2, "balancing"))
            self.assertTrue(tx.get("stand") == switch_raw(True))
            status = tx.lower()
            self.assertEqual(status.balance_state, 0)
            self.assertTrue(wait_until(lambda: link.status().posture_name == "ready", 1.0))
            tx.disarm()

    def test_03_macros_flat_and_standing(self):
        link = self.link
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            time.sleep(1.0)                                            # still + idle level before a press
            status = tx.macro("jump")
            self.assertEqual(status.posture_name, "ready")
            arm = status.to_dict()["motors"][4]["pos"]
            self.assertAlmostEqual(arm, 0.0, delta=0.2)               # arms home after the jump
            tx.stand_up()
            time.sleep(1.2)
            with self.assertRaisesRegex(ControlDenied, "refused"):
                tx.macro("jump")                                       # flat only
            tx.macro("twirl", wait=False)
            self.assertTrue(wait_until(lambda: link.status().macro_name == "twirl", 1.0))
            self.assertTrue(wait_until(lambda: link.status().posture_name == "balancing", 15.0))
            tx.lower()
            tx.disarm()

    def test_04_flip_over_and_back(self):
        link = self.link
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            time.sleep(1.0)
            tx.macro("flip", timeout=90)
            status = link.status()
            self.assertLess(abs(status.tilt), 5.0)
            self.assertEqual(status.posture_name, "ready")
            self.assertEqual(status.balance_state, 0)                  # no stand-up with SD down
            tx.disarm()

    def test_05_on_its_back_with_sd_up_self_rights_then_stands(self):
        link = self.link
        self.sim(link, tilt=-170)
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            self.assertTrue(wait_until(lambda: link.status().posture_name == "on_back", 2.0))
            status = tx.stand_up(retry=True, timeout=90)
            self.assertEqual((status.balance_state, status.posture_name), (2, "balancing"))
            tx.lower()
            tx.disarm()


class LegacyControlTests(EmulatorCase):
    """Robots before posture (the installed image until updated): CH7 + CH11 taps."""
    EMULATOR_ARGS = dict(legacy_controls=True)

    def test_stand_up_and_lower_with_taps(self):
        link = self.open()
        self.assertFalse(link.hello.capabilities & P.Capability.POSTURE)
        with VirtualTransmitter(link) as tx:
            self.assertFalse(tx.posture)
            tx.take_control()
            self.assertEqual(tx.channels()[2], P.CRSF_MID)            # CH3 untouched
            tx.arm()
            self.assertEqual(tx.stand_up().balance_state, 2)
            self.assertEqual(link.status().posture_name, "off")
            self.assertEqual(tx.lower().balance_state, 0)
            with self.assertRaises(ControlDenied):
                tx.macro("jump")
            tx.disarm()


class EmulatorLogTests(EmulatorCase):
    EMULATOR_ARGS = dict(saved_log=True)

    def test_download_is_verified_repeatable_and_matches_wifi_path(self):
        link = self.open()
        with tempfile.TemporaryDirectory() as d:
            first = link.download_log(Path(d) / "a.bal")
            info = dict(link.last_transfer)
            second = link.download_log(Path(d) / "b.bal")
            self.assertTrue(filecmp.cmp(first, second, shallow=False))
            data = first.read_bytes()
            self.assertEqual(data[:4], b"BAL2")
            self.assertEqual((info["sample_count"], info["size"]), (150, 388 + 150 * 240))
            self.assertEqual(info["crc32"], f"{logfile.crc32(data):08x}")
            with self.assertRaises(FileExistsError):
                link.download_log(first)
            # Wi-Fi /api/log.bin with the same bytes produces an identical file.
            host, _, stop = serve_log_bin(body=data, headers=log_headers(data))
            try:
                via_wifi = wifi.download_log_bin(host, Path(d) / "c.bal", token=TOKEN)
            finally:
                stop()
            self.assertTrue(filecmp.cmp(first, via_wifi, shallow=False))
        # Robot refuses snapshots while armed.
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            with self.assertRaises(RobotRefused) as ctx:
                link.log_info()
            self.assertEqual(ctx.exception.code, P.Code.NOT_ALLOWED)

    def test_cli_log_json(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d) / "cli.bal"
            proc = subprocess.run([sys.executable, str(REPO / "hop"), "link", "log", "--port", self.emu.url,
                                   "--output", str(out), "--json"], capture_output=True, text=True, timeout=30,
                                  env=dict(os.environ, HOPSCOTCH_API_TOKEN=TOKEN))
            self.assertEqual(proc.returncode, 0, proc.stderr)
            data = json.loads(proc.stdout)
            self.assertEqual((data["path"], data["sample_count"]), (str(out), 150))
            logfile.verify_bal(out.read_bytes())


class EmulatorLossyLinkTests(EmulatorCase):
    """--drop-every 7 loses every 7th LogData/LiveSample notification."""

    EMULATOR_ARGS = dict(saved_log=True, drop_every=7)

    def test_lossy_download_and_live_gap_accounting(self):
        link = self.open()
        with tempfile.TemporaryDirectory() as d:
            first = link.download_log(Path(d) / "a.bal")
            self.assertGreater(link.last_transfer["rerequests"], 0)
            second = link.download_log(Path(d) / "b.bal", window=4096)
            self.assertTrue(filecmp.cmp(first, second, shallow=False))
            self.assertGreater(link.conn.stats.robot_seq_gaps, 0)
            link.stream(live=True)
            with VirtualTransmitter(link) as tx:
                tx.take_control()
                tx.arm()
                tx.stand_up()
                time.sleep(0.3)
                tx.lower()
            self.assertGreater(link.stats.live_gaps, 0)
            run = link.download_log(Path(d) / "run.bal")
            summary = logfile.verify_bal(run.read_bytes())
            self.assertGreater(summary.sample_count, 50)
            self.assertNotEqual(run.read_bytes(), first.read_bytes())


class EmulatorOtaTests(EmulatorCase):
    def test_ota_with_rewind_lost_final_ack_and_slot_flips(self):
        link = self.open()
        image = esp_image(200 * 1024)
        old_slot = link.hello.slot
        progress = []

        # Drop one OtaData frame on the way out: the robot reports the gap (OtaAck Busy) and we rewind.
        original_send = link.conn.send_frame
        dropped = []

        def lossy_send(type_, payload=b"", **kw):
            if type_ == P.Type.OTA_DATA and not dropped and struct.unpack_from("<I", payload)[0] == 60 * P.MAX_CHUNK:
                dropped.append(True)
                return 0
            return original_send(type_, payload, **kw)
        link.conn.send_frame = lossy_send
        report = link.ota(image, progress=lambda done, total: progress.append(done))
        link.conn.send_frame = original_send
        self.assertTrue(dropped)
        self.assertGreaterEqual(report["rewinds"], 1)
        self.assertEqual((report["old_slot"], report["new_slot"]), (old_slot, "app1" if old_slot == "app0" else "app0"))
        self.assertEqual(progress[-1], len(image))
        self.assertEqual(progress, sorted(progress))
        self.assertTrue(link.authenticated)
        self.assertNotIn("maintenance", report["status_after"]["flags"])
        self.ota_bytes_per_second = report["throughput_bytes_per_second"]

        # Lose the final OtaAck on the way in: the end-of-image probe recovers it.
        original_handle = link.conn._handle_packet
        lost = []

        def lossy_handle(chan, body):
            if (chan == P.CHAN_LINK and body[0] == P.Type.OTA_ACK and not lost
                    and P.OtaAck.unpack(body[2:]).next_offset == len(image)):
                lost.append(True)
                return
            original_handle(chan, body)
        link.conn._handle_packet = lossy_handle
        report2 = link.ota(esp_image(200 * 1024, seed=2), ack_timeout=0.3)
        link.conn._handle_packet = original_handle
        self.assertTrue(lost)
        self.assertGreaterEqual(report2["probes"], 1)
        self.assertEqual(report2["new_slot"], old_slot)

    def test_ota_refusals_and_abort(self):
        link = self.open()
        with self.assertRaisesRegex(ImageError, "trailer"):
            bad = bytearray(esp_image(4096))
            bad[100] ^= 1
            link.ota(bytes(bad))
        with self.assertRaisesRegex(ImageError, "ESP application"):
            link.ota(b"\x00" * 4096)
        with self.assertRaisesRegex(ImageError, "manifest mismatch"):
            link.ota(esp_image(4096), manifest={"application_bytes": 1, "application_sha256": "x", "esp_image_digest": "y"})
        with VirtualTransmitter(link) as tx:
            tx.take_control()
            tx.arm()
            with self.assertRaisesRegex(OtaError, "not idle"):
                link.ota(esp_image(8192))
        slot = link.say_hello().slot
        link.authenticate()

        def interrupt(done, total):
            if done > total // 2:
                raise KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            link.ota(esp_image(64 * 1024), progress=interrupt)
        status = link.wait_status(lambda s: not s.has(P.StatusFlag.MAINTENANCE), 1.0, what="OTA abort")
        self.assertTrue(status.has(P.StatusFlag.MAINTENANCE_ALLOWED))
        self.assertEqual(link.say_hello().slot, slot)        # aborted image never booted


class HopEmulatorCommandTests(EmulatorCase):
    """`hop emulator` starts a usable emulator and cleans it up on SIGTERM."""

    @classmethod
    def setUpClass(cls):
        if _EMULATOR is None:
            raise unittest.SkipTest(f"link emulator unavailable: {_EMULATOR_ERROR}")

    def test_hop_emulator_serves_link_commands(self):
        proc = subprocess.Popen([sys.executable, str(REPO / "hop"), "emulator", "--token", TOKEN],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)

        def cleanup():
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            proc.wait(5)
            proc.stdout.close()
        self.addCleanup(cleanup)
        url = None
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and url is None:
            line = proc.stdout.readline()
            if "--port socket://" in line:
                url = line.split("--port ", 1)[1].split()[0]
        self.assertIsNotNone(url)
        with RobotLink(url, token=TOKEN) as link:
            link.connect(timeout=5)
            self.assertEqual(link.status().to_dict()["balance_state_name"], "idle")
        proc.terminate()
        self.assertEqual(proc.wait(5), 0)
        # The child emulator went with it: nothing listens on the port any more.
        with self.assertRaises(LinkClosed):
            RobotLink(url).close()


if __name__ == "__main__":
    unittest.main()
