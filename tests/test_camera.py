"""Camera tools (hoptools.camera) without the camera.

Covers API-key lookup, secret redaction, the Protect client against a local
http.server, video/robot clock math, JSONL telemetry runs, .bal matching,
time parsing, the ffmpeg lifeline and (when ffmpeg is installed) OSD clock
calibration, frame extraction, contact sheets and subtitle muxing on a
synthetic video. No LAN address, camera or robot is contacted.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from hoptools.camera import media, protect, timing  # noqa: E402
from hoptools.camera.cli import _merge_picks  # noqa: E402
from hoptools.camera.recorder import _LIFELINE, calibrate  # noqa: E402

HAVE_FFMPEG = shutil.which("ffmpeg") is not None and shutil.which("ffprobe") is not None
try:
    import PIL  # noqa: F401
    HAVE_PIL = True
except ImportError:
    HAVE_PIL = False

KEY = "k" * 32
CAM_ID = "cam0001"
JPEG = b"\xff\xd8\xff\xe0" + b"\x00" * 64


class KeyAndRedactionTests(unittest.TestCase):
    def test_env_key_wins(self) -> None:
        with mock.patch.dict(os.environ, {"HOP_PROTECT_API_KEY": " abc \n"}):
            self.assertEqual(protect.api_key(), "abc")

    def test_key_file_found_upward_from_worktree(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / ".secrets").mkdir()
            (project / ".secrets" / "protect_api_key").write_text(KEY + "\n")
            worktree = project / "worktrees" / "task"
            worktree.mkdir(parents=True)
            env = {k: v for k, v in os.environ.items() if not k.startswith("HOP_PROTECT_API_KEY")}
            with mock.patch.dict(os.environ, env, clear=True):
                self.assertEqual(protect.api_key(worktree), KEY)

    def test_missing_key_message_has_no_secret(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            env = {k: v for k, v in os.environ.items() if not k.startswith("HOP_PROTECT_API_KEY")}
            env["HOP_PROTECT_API_KEY_FILE"] = str(Path(tmp) / "absent")
            with mock.patch.dict(os.environ, env, clear=True):
                with self.assertRaises(protect.CameraError) as ctx:
                    protect.api_key(Path(tmp))
        self.assertIn(".secrets/protect_api_key", str(ctx.exception))

    def test_redact_stream_urls(self) -> None:
        text = "open rtsps://192.168.1.1:7441/AbCdEf123456?enableSrtp failed; rtsp://h:7447/x ok"
        out = protect.redact(text)
        self.assertNotIn("AbCdEf123456", out)
        self.assertNotIn("7447/x", out)
        self.assertEqual(out.count("<redacted>"), 2)


class FakeProtect(BaseHTTPRequestHandler):
    seen_keys: list[str] = []

    def log_message(self, *args: object) -> None:
        pass

    def _send(self, code: int, body: bytes, ctype: str = "application/json") -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        FakeProtect.seen_keys.append(self.headers.get("X-API-KEY", ""))
        if self.headers.get("X-API-KEY") != KEY:
            return self._send(401, b'{"error":"unauthorized"}')
        path = self.path.split("?")[0]
        base = "/proxy/protect/integration/v1/"
        if path == base + "meta/info":
            return self._send(200, b'{"applicationVersion":"7.3.74"}')
        if path == base + "cameras":
            cams = [dict(id="other", name="Some Other Camera", type="X", state="CONNECTED"),
                    dict(id=CAM_ID, name="Project Camera", type="UVC G6 Instant", state="CONNECTED",
                         osdSettings=dict(isDateEnabled=True))]
            return self._send(200, json.dumps(cams).encode())
        if path == base + f"cameras/{CAM_ID}/snapshot":
            return self._send(200, JPEG, "image/jpeg")
        if path == base + f"cameras/{CAM_ID}/rtsps-stream":
            return self._send(200, json.dumps(dict(high="rtsps://h:7441/SECRETTOKEN?enableSrtp", medium=None,
                                                   low=None, package=None)).encode())
        return self._send(404, b'{"error":"Entity \'endpoint\' not found"}')


class ProtectClientTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.server = ThreadingHTTPServer(("127.0.0.1", 0), FakeProtect)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.base = f"http://127.0.0.1:{cls.server.server_address[1]}/proxy/protect/integration/v1"

    @classmethod
    def tearDownClass(cls) -> None:
        cls.server.shutdown()
        cls.server.server_close()

    def client(self, key: str = KEY) -> protect.ProtectClient:
        return protect.ProtectClient("127.0.0.1", key, base_url=self.base, timeout=5)

    def test_find_status_and_streams(self) -> None:
        cam = protect.ProjectCamera(self.client())
        st = cam.status()
        self.assertEqual(st["camera"]["id"], CAM_ID)
        self.assertTrue(st["osd_date_enabled"])
        self.assertEqual(st["stream_shares"], dict(high=True, medium=False, low=False, package=False))
        self.assertNotIn("SECRETTOKEN", json.dumps(st))
        self.assertIn("SECRETTOKEN", cam.stream_url("high"))
        with self.assertRaises(protect.CameraError) as ctx:
            cam.stream_url("medium")
        self.assertIn("stream-share enable", str(ctx.exception))
        self.assertTrue(all(k == KEY for k in FakeProtect.seen_keys))

    def test_only_the_named_camera(self) -> None:
        with mock.patch.dict(os.environ, {"HOP_CAMERA_NAME": "Missing Camera"}):
            with self.assertRaises(protect.CameraError):
                self.client().find_camera()

    def test_snapshot_written(self) -> None:
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(media, "jpeg_size", return_value=(1, 1)):
            r = protect.ProjectCamera(self.client()).snapshot(Path(tmp) / "s.jpg")
            self.assertEqual(Path(r["path"]).read_bytes(), JPEG)
            self.assertLessEqual(r["requested_host_time"], r["received_host_time"])

    def test_rejected_key(self) -> None:
        with self.assertRaises(protect.CameraError) as ctx:
            self.client("wrong").version()
        self.assertIn("API key rejected", str(ctx.exception))
        self.assertNotIn("wrong", str(ctx.exception))


class ClockMathTests(unittest.TestCase):
    def test_arrival_offset_is_lower_envelope(self) -> None:
        reports = [(100.0, 0.0), (100.9, 0.7), (101.05, 1.0), (101.5, 1.3), (102.2, 2.0)]
        self.assertAlmostEqual(timing.arrival_offset(reports), 100.05)
        self.assertIsNone(timing.arrival_offset([(1.0, 0.0)]))

    def test_tick_phase_robust_and_wraps(self) -> None:
        ticks = [k + 0.97 + (0.03 if k % 2 else 0.0) for k in range(12)] + [4.0, 8.0, 2.5]
        fit = timing.tick_phase(ticks)
        self.assertIsNotNone(fit)
        self.assertLess(abs(timing._circ(fit.phase - 0.985)), 0.01)
        self.assertEqual(fit.support, 14)          # 12 ticks + the two near-wrap outliers at x.00
        self.assertIsNone(timing.tick_phase([0.1, 1.5, 2.9]))

    def test_solve_offset_matches_measured_session(self) -> None:
        # 2026-11-28 measurement: arrival 262.019, ticks at media x.40, 30 fps -> latency ~0.40 s.
        offset, latency = timing.solve_offset(262.019, 0.40, 30.0)
        self.assertAlmostEqual(offset + 0.40 - 1 / 60, round(offset + 0.40 - 1 / 60), places=6)
        self.assertAlmostEqual(latency, 0.4023, places=3)
        offset, latency = timing.solve_offset(262.019, 0.40, 30.0, min_latency=0.5)
        self.assertAlmostEqual(latency, 1.4023, places=3)

    def test_detect_ticks_skips_keyframes(self) -> None:
        counts = [(i / 30, 0) for i in range(1, 300)]
        for t in (0.433, 1.4, 2.433, 3.367, 4.433, 5.367, 6.433, 7.367, 8.433, 9.367):
            counts[round(t * 30) - 1] = (round(t * 30) / 30, 80)
        counts[59] = (2.0, 70)                        # keyframe transient
        ticks = timing.detect_ticks(counts, pixels=720, duration_s=10, keyframes=[0.0, 2.0])
        self.assertEqual(len(ticks), 10)
        self.assertNotIn(2.0, ticks)

    def test_parse_time_forms(self) -> None:
        clock = timing.VideoClock(offset=1795910000.0, method="osd")
        tel = timing.Telemetry()
        tel.runs = [dict(run=0, robot_offset=1795910010.0)]
        self.assertEqual(timing.parse_time("12.5", clock), 12.5)
        self.assertEqual(timing.parse_time("v3", clock), 3.0)
        self.assertAlmostEqual(timing.parse_time("1795910020.25", clock), 20.25)
        self.assertAlmostEqual(timing.parse_time("ms4520", clock, tel=tel), 14.52)
        local = datetime.fromtimestamp(1795910030.5)
        self.assertAlmostEqual(timing.parse_time(local.strftime("%H:%M:%S.%f"), clock), 30.5, places=3)
        self.assertAlmostEqual(timing.parse_time(local.isoformat(), clock), 30.5, places=3)
        with self.assertRaises(ValueError):
            timing.parse_time("ms10", clock)

    def test_merge_picks(self) -> None:
        merged = _merge_picks([(1.0, "a"), (1.01, "b"), (1.01, "b"), (2.0, ""), (2.005, "c")])
        self.assertEqual(merged, [(1.0, "a; b"), (2.0, "c")])


def _sample_line(index: int, t_ms: int, host: float, raw: str = "") -> str:
    return json.dumps(dict(kind="sample", index=index, host_time=host, sample=dict(t_ms=t_ms, state=2, roll=85.0),
                           raw=raw))


class TelemetryTests(unittest.TestCase):
    def write(self, lines: list[str]) -> Path:
        tmp = tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False)
        tmp.write("\n".join(lines))
        tmp.close()
        self.addCleanup(os.unlink, tmp.name)
        return Path(tmp.name)

    def test_runs_and_lower_envelope(self) -> None:
        lines = [json.dumps(dict(kind="status", host_time=999.0, balance_state_name="idle", tilt=0.0, rate=0.0))]
        lags = [0.030, 0.012, 0.050, 0.020]
        lines += [_sample_line(i, i * 20, 1000.0 + i * 0.02 + lags[i]) for i in range(4)]
        lines += [_sample_line(i, i * 20, 2000.0 + i * 0.02 + 0.015) for i in range(3)]
        lines.append('{"kind": "sample", "index": 9, "host_ti')          # killed recorder: partial line
        tel = timing.load_jsonl(self.write(lines))
        self.assertEqual(len(tel.runs), 2)
        self.assertAlmostEqual(tel.runs[0]["robot_offset"], 1000.012)
        self.assertAlmostEqual(tel.runs[1]["robot_offset"], 2000.015)
        self.assertAlmostEqual(tel.samples[3]["robot_time"], 1000.072)
        self.assertEqual(len(tel.statuses), 1)
        self.assertEqual(tel.start, 999.0)
        hit = timing.nearest(tel.samples, 1000.050, key="robot_time", max_gap=0.02)
        self.assertEqual(hit["index"], 2)
        self.assertIsNone(timing.nearest(tel.samples, 1500.0, key="robot_time"))

    def test_bal_matches_its_run(self) -> None:
        from hoptools.telemetry import encode_bal, schema
        samples = [dict(t_ms=i * 20, state=2, roll=80.0 + i) for i in range(5)]
        bal = encode_bal(samples)
        size = schema.sample_size(schema.CURRENT_SCHEMA)
        raws = [bal[schema.HEADER_SIZE + i * size:schema.HEADER_SIZE + (i + 1) * size].hex() for i in range(5)]
        lines = [_sample_line(i, i * 20, 50.0 + i * 0.02, "00" * size) for i in range(3)]
        lines += [_sample_line(i, i * 20, 70.0 + i * 0.02 + 0.01, raws[i]) for i in range(5)]
        tel = timing.load_jsonl(self.write(lines))
        run = timing.bal_run_offset(tel, bal)
        self.assertEqual(run["run"], 1)
        self.assertEqual(run["matched_records"], 5)
        self.assertAlmostEqual(run["robot_offset"], 70.01)


class LifelineTests(unittest.TestCase):
    def test_eof_stops_child_and_returns_its_status(self) -> None:
        proc = subprocess.Popen(["/bin/bash", "-c", _LIFELINE, "lifeline", "sleep", "30"], stdin=subprocess.PIPE,
                                start_new_session=True)
        time.sleep(1.5)                              # longer than a bash 3.2 `read -t 1` would allow
        self.assertIsNone(proc.poll(), "child must keep running while the lifeline is open")
        started = time.monotonic()
        proc.stdin.close()
        proc.wait(timeout=5)
        self.assertLess(time.monotonic() - started, 3)
        self.assertEqual(proc.returncode, 143)       # sleep got SIGTERM

    def test_child_exit_ends_wrapper(self) -> None:
        proc = subprocess.Popen(["/bin/bash", "-c", _LIFELINE, "lifeline", "sh", "-c", "exit 7"],
                                stdin=subprocess.PIPE, start_new_session=True)
        self.assertEqual(proc.wait(timeout=5), 7)
        proc.stdin.close()


@unittest.skipUnless(HAVE_FFMPEG and HAVE_PIL, "needs ffmpeg/ffprobe and Pillow")
class SyntheticVideoTests(unittest.TestCase):
    """A 1280x720 video whose OSD seconds box changes at media x.400 s, like the real camera."""

    FPS = 30
    SECONDS = 12
    PHASE = 0.40

    @classmethod
    def setUpClass(cls) -> None:
        cls.tmp = tempfile.TemporaryDirectory()
        cls.dir = Path(cls.tmp.name) / "rec"
        cls.dir.mkdir()
        w, h = 1280, 720
        x, y, rw, rh = media.osd_region_px(w, h)
        patterns = [bytes((255 if ((i + j * 3 + d * 7) % 5) < 2 else 20) for i in range(rw)) for d in range(10)
                    for j in range(rh)]
        frames = bytearray()
        for n in range(cls.FPS * cls.SECONDS):
            t = n / cls.FPS
            digit = int(t - cls.PHASE + 1) % 10 if t >= cls.PHASE else 0
            frame = bytearray(b"\x30" * (w * h))
            for j in range(rh):
                row = patterns[digit * rh + j]
                start = (y + j) * w + x
                frame[start:start + rw] = row
            frames += frame
        cls.video = cls.dir / "video.mkv"
        subprocess.run(["ffmpeg", "-v", "error", "-f", "rawvideo", "-pix_fmt", "gray", "-s", f"{w}x{h}", "-r",
                        str(cls.FPS), "-i", "pipe:0", "-c:v", "mpeg4", "-q:v", "2", "-g", "60", "-y", str(cls.video)],
                       input=bytes(frames), check=True)
        cls.arrival = 1795910262.019
        (cls.dir / "recording.json").write_text(json.dumps(dict(
            format="hopscotch-camera-recording/1", video="video.mkv", quality="medium",
            camera=dict(name="Project Camera"), arrival=dict(offset=cls.arrival))))

    @classmethod
    def tearDownClass(cls) -> None:
        cls.tmp.cleanup()

    def test_calibrate_recovers_phase(self) -> None:
        clock = calibrate(self.dir)
        self.assertEqual(clock["method"], "osd")
        self.assertEqual(clock["osd_windows"][0]["fit"]["support"], self.SECONDS)
        # The digit flips at media x.400: that frame must map to a whole host second (within one frame;
        # the fit assumes flips land half a frame after the boundary on average, so ~1/60 s here).
        boundary_host = clock["offset"] + self.PHASE
        self.assertLess(abs(boundary_host - round(boundary_host)), 1 / self.FPS)
        self.assertTrue(0.05 <= clock["latency_s"] < 1.05)
        self.assertLessEqual(clock["offset"], self.arrival - 0.05)
        doc = json.loads((self.dir / "recording.json").read_text())
        self.assertEqual(doc["clock"]["method"], "osd")

    def test_frames_sheet_and_subtitles(self) -> None:
        out = Path(self.tmp.name) / "frames"
        a = media.extract_frame(self.video, 1.0, out / "a.jpg", width=320)
        b = media.extract_frame(self.video, 5.5, out / "b.jpg", width=320)
        sheet = media.contact_sheet([(a, "v 1.00s\nidle"), (b, "v 5.50s\nnote: drive")], out / "sheet.jpg",
                                    columns=2, title="test")
        from PIL import Image
        with Image.open(sheet) as im:
            self.assertGreater(im.width, 640)
        srt = media.write_srt([(0.0, 0.2, "line one\nline two"), (0.2, 0.4, "x")], out / "t.srt")
        self.assertIn("00:00:00,200 --> 00:00:00,400", srt.read_text())
        mp4 = media.mux_subtitles(self.video, srt, out / "annotated.mp4")
        streams = subprocess.run(["ffprobe", "-v", "error", "-show_entries", "stream=codec_name", "-of", "csv=p=0",
                                  str(mp4)], capture_output=True, text=True).stdout.split()
        self.assertEqual(streams, ["mpeg4", "mov_text"])


if __name__ == "__main__":
    unittest.main()
