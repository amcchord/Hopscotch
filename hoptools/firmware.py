"""Application image validation and build packaging for `hop build` / `hop ota`.

Packages live in ``output/firmware/<short-sha>[-dirty]/`` (ignored by Git) as
``firmware.bin`` + ``manifest.json``. The manifest carries the three identity
fields that ``scripts/robot_wifi.py ota --manifest`` verifies
(`application_bytes`, `application_sha256`, `esp_image_digest`) plus the
source commit, dirty flag, build time, PlatformIO environment and sizes.
"""
from __future__ import annotations

import hashlib
import json
import re
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .link.errors import ImageError

ROOT = Path(__file__).resolve().parents[1]
PIO_ENV = "m5stack-atoms3r"
PACKAGE_ROOT = ROOT / "output" / "firmware"
_SIZE_RE = re.compile(r"^(RAM|Flash):.*?\(used (\d+) bytes from (\d+) bytes\)", re.M)


def application_identity(image: bytes, manifest: dict | None = None) -> dict[str, Any]:
    """Same checks as scripts/robot_wifi.py: ESP app header (0xE9), SHA-256 trailer, manifest match."""
    from .link.wifi import load_robot_wifi

    try:
        return load_robot_wifi().application_identity(image, manifest)
    except ValueError as exc:
        raise ImageError(str(exc)) from None


def load_manifest(path: Path | None) -> dict | None:
    return json.loads(Path(path).read_text()) if path else None


def _git(repo: Path, *args: str) -> str | None:
    try:
        out = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout.strip() if out.returncode == 0 else None


def git_identity(repo: Path = ROOT) -> dict[str, Any]:
    status = _git(repo, "status", "--porcelain", "--untracked-files=no")
    return dict(source_commit=_git(repo, "rev-parse", "HEAD"),
                source_short=_git(repo, "rev-parse", "--short", "HEAD"),
                source_branch=_git(repo, "rev-parse", "--abbrev-ref", "HEAD"),
                dirty=bool(status) if status is not None else None)


def parse_sizes(build_log: str) -> dict[str, int]:
    sizes: dict[str, int] = {}
    for kind, used, total in _SIZE_RE.findall(build_log or ""):
        if kind == "Flash":
            sizes.update(flash_used_bytes=int(used), flash_capacity_bytes=int(total))
        else:
            sizes.update(static_ram_bytes=int(used), static_ram_capacity_bytes=int(total))
    return sizes


def run_build(repo: Path = ROOT, env: str = PIO_ENV) -> tuple[int, str]:
    """Runs ./scripts/build.sh <env>, echoing output; returns (exit code, captured output)."""
    proc = subprocess.Popen(["./scripts/build.sh", env], cwd=repo, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    captured = []
    assert proc.stdout is not None
    for line in proc.stdout:
        print(line, end="", flush=True)
        captured.append(line)
    return proc.wait(), "".join(captured)


IDENTITY_MARKER = b"HOPSCOTCH_GIT="   # src/main.cpp kBuildIdentity (scripts/build_info.py value)


def embedded_identity_check(image: bytes, git: dict[str, Any]) -> None:
    """Refuses a binary whose embedded git identity is not this checkout.

    Building before committing and packaging afterwards would make the robot
    report a different commit than the manifest. Images without the marker
    (older firmware, synthetic test images) are not checked.
    """
    at = image.find(IDENTITY_MARKER)
    commit = git.get("source_commit") or ""
    if at < 0 or not commit:
        return
    end = image.find(b"\0", at)
    embedded = image[at + len(IDENTITY_MARKER):end if end > 0 else at + 64].decode("ascii", "replace")
    expected = commit[:9] + ("+dirty" if git.get("dirty") else "")
    if embedded != expected:
        raise ImageError(f"firmware.bin reports git {embedded!r} but this checkout is {expected!r}; "
                         "rebuild with ./hop build (do not package a binary built before committing)")


def package_build(firmware: Path | None = None, *, repo: Path = ROOT, env: str = PIO_ENV,
                  out_root: Path | None = None, build_log: str = "",
                  built_utc: str | None = None) -> Path:
    """Copies a validated firmware.bin + manifest.json into output/firmware/<sha>[-dirty]/.

    Returns the package directory. An identical existing package is reused; a
    different one with the same name gets a timestamp suffix (never overwritten).
    """
    firmware = Path(firmware) if firmware else repo / ".pio" / "build" / env / "firmware.bin"
    if not firmware.exists():
        raise ImageError(f"{firmware} not found; run the build first")
    image = firmware.read_bytes()
    identity = application_identity(image)
    git = git_identity(repo)
    embedded_identity_check(image, git)
    now = datetime.now(timezone.utc)
    built = built_utc or datetime.fromtimestamp(firmware.stat().st_mtime, timezone.utc).isoformat()
    manifest: dict[str, Any] = dict(
        kind="hopscotch-application", **identity, **git, built_utc=built, packaged_utc=now.isoformat(),
        environment=env, target="esp32s3", application_offset="0x10000",
        files={"firmware.bin": dict(bytes=len(image), sha256=identity["application_sha256"])},
        **parse_sizes(build_log))
    elf = firmware.with_suffix(".elf")
    if elf.exists():
        manifest["elf_sha256"] = hashlib.sha256(elf.read_bytes()).hexdigest()
    name = (git["source_short"] or "unknown") + ("-dirty" if git["dirty"] or git["dirty"] is None else "")
    root = Path(out_root) if out_root else repo / "output" / "firmware"
    dest = root / name
    if dest.exists():
        try:
            existing = json.loads((dest / "manifest.json").read_text())
        except (OSError, ValueError):
            existing = {}
        if existing.get("application_sha256") == identity["application_sha256"]:
            return dest
        dest = root / f"{name}-{now.strftime('%Y%m%dT%H%M%SZ')}"
    dest.mkdir(parents=True, exist_ok=False)
    with (dest / "firmware.bin").open("xb") as f:
        f.write(image)
    with (dest / "manifest.json").open("x") as f:
        f.write(json.dumps(manifest, indent=2) + "\n")
    return dest


def newest_package(out_root: Path | None = None) -> Path | None:
    """The most recently packaged build directory, or None."""
    root = Path(out_root) if out_root else PACKAGE_ROOT
    best: tuple[str, float, Path] | None = None
    for manifest in root.glob("*/manifest.json"):
        try:
            stamp = json.loads(manifest.read_text()).get("packaged_utc", "")
        except (OSError, ValueError):
            continue
        key = (stamp, manifest.stat().st_mtime, manifest.parent)
        if best is None or key[:2] > best[:2]:
            best = key
    return best[2] if best else None
