"""Build and run the native virtual robot + bridge (tests/link_emulator.cpp).

    with Emulator(token="test-token") as emu:
        link = RobotLink(emu.url)       # socket://127.0.0.1:<port>

The emulator runs the real firmware LinkSession and RC arbiter; motors,
balance, flash and the GX12 are simulated (see the source header).
"""
from __future__ import annotations

import shutil
import subprocess
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCES = [ROOT / "tests" / "link_emulator.cpp", ROOT / "src" / "link_session.cpp"]
DEPENDS = SOURCES + [ROOT / "src" / name for name in ("link_session.h", "rc_source.h", "link_status.h",
                                                       "balance_telemetry.h", "network_snapshot.h",
                                                       "posture.h", "macros.h")] + [
    ROOT / "lib" / "hoplink" / "src" / "hoplink.h", ROOT / "lib" / "hoplink" / "src" / "hoplink_sha256.h"]
BINARY = ROOT / "output" / "link_emulator"


def compiler() -> str | None:
    return shutil.which("clang++") or shutil.which("c++") or shutil.which("g++")


def build(binary: Path = BINARY, *, force: bool = False) -> Path:
    """Compiles the emulator if missing or older than its sources; returns the binary path."""
    cxx = compiler()
    newest = max((p.stat().st_mtime for p in DEPENDS if p.exists()), default=0)
    if not force and binary.exists() and binary.stat().st_mtime >= newest:
        return binary
    if cxx is None:
        raise RuntimeError("no C++ compiler (clang++) found to build the link emulator")
    binary.parent.mkdir(parents=True, exist_ok=True)
    cmd = [cxx, "-std=c++17", "-O1", f"-I{ROOT / 'src'}", f"-I{ROOT / 'lib' / 'hoplink' / 'src'}",
           *map(str, SOURCES), "-o", str(binary)]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode:
        raise RuntimeError(f"emulator build failed:\n{proc.stderr[-4000:]}")
    return binary


class Emulator:
    """A running emulator process; terminates (then kills) it on stop()/exit."""

    def __init__(self, *, port: int = 0, token: str = "test-token", drop_every: int = 0,
                 saved_log: bool = False, start_disconnected: bool = False, binary: Path | None = None,
                 echo: bool = False, legacy_controls: bool = False):
        self.args = [str(binary or build()), "--port", str(port), "--token", token]
        if drop_every:
            self.args += ["--drop-every", str(drop_every)]
        if saved_log:
            self.args.append("--saved-log")
        if start_disconnected:
            self.args.append("--start-disconnected")
        if legacy_controls:
            self.args.append("--legacy-controls")
        self.token = token
        self.echo = echo
        self.proc: subprocess.Popen | None = None
        self.port = 0

    @property
    def url(self) -> str:
        return f"socket://127.0.0.1:{self.port}"

    def start(self, timeout: float = 10.0) -> "Emulator":
        self.proc = subprocess.Popen(self.args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        line_box: list[str] = []
        reader = threading.Thread(target=lambda: line_box.append(self.proc.stdout.readline()), daemon=True)
        reader.start()
        reader.join(timeout)
        line = line_box[0] if line_box else ""
        if not line.startswith("LISTENING "):
            self.stop()
            raise RuntimeError(f"emulator did not start: {line!r}")
        self.port = int(line.split()[1])
        # Keep draining output so the child can never block on a full pipe.
        threading.Thread(target=self._drain, daemon=True).start()
        return self

    def _drain(self) -> None:
        stream = self.proc.stdout if self.proc else None
        try:
            for line in stream or ():
                if self.echo:
                    print(line, end="", flush=True)
        except (ValueError, OSError):   # closed by stop()
            pass

    def wait(self) -> int:
        assert self.proc
        return self.proc.wait()

    def stop(self) -> None:
        proc, self.proc = self.proc, None
        if proc is None:
            return
        if proc.poll() is not None:
            if proc.stdout:
                proc.stdout.close()
            return
        proc.terminate()
        try:
            proc.wait(0.5)
        except subprocess.TimeoutExpired:
            # SIGTERM can interrupt select() and leave the emulator blocked in accept(); kill it.
            proc.kill()
            proc.wait(5)
        finally:
            if proc.stdout:
                proc.stdout.close()

    def __enter__(self) -> "Emulator":
        return self.start()

    def __exit__(self, *exc: object) -> None:
        self.stop()
