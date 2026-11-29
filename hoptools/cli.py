"""`hop`: one front door for Hopscotch host tools.

    ./hop link status [--port socket://127.0.0.1:N] [--json]
    ./hop link watch --live --seconds 10 --jsonl output/run.jsonl
    ./hop link log [--output FILE.bal] [--bundle]
    ./hop wifi log | status | disarm | reconnect | ota ...
    ./hop build ; ./hop ota [--via ble|wifi]
    ./hop emulator            # virtual robot + bridge for trying all of the above
    ./hop camera status | snapshot | record | frames | sync   # test-area camera (docs/CAMERA.md)

Exit status: 0 ok, 1 failure (message on stderr, or {"ok": false, ...} with
--json), 2 usage, 130 interrupted. No command moves the robot: `hop` never
takes RC control; scripts do that explicitly with hoptools.link.rc.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

from .link import protocol as P
from .link.errors import LinkError

ROOT = Path(__file__).resolve().parents[1]
ROBOT_WIFI = ROOT / "scripts" / "robot_wifi.py"
DEFAULT_SECRETS = ROOT / "src" / "network_secrets.h"


# ---------------------------------------------------------------------------
# output helpers
# ---------------------------------------------------------------------------
def _json_default(obj: Any) -> Any:
    if isinstance(obj, (bytes, bytearray)):
        return obj.hex()
    if isinstance(obj, Path):
        return str(obj)
    return str(obj)


def emit(args: argparse.Namespace, data: dict[str, Any], text: str | Callable[[], str]) -> None:
    if getattr(args, "json", False):
        print(json.dumps(data, default=_json_default))
    else:
        print(text() if callable(text) else text)


def progress_bar(label: str) -> Callable[[int, int], None]:
    state = {"last": 0.0}

    def report(done: int, total: int) -> None:
        now = time.monotonic()
        if now - state["last"] >= 0.5 or done >= total:
            state["last"] = now
            print(f"\r{label}: {done}/{total} bytes ({100 * done / max(total, 1):.0f}%)",
                  end="\n" if done >= total else "", file=sys.stderr, flush=True)
    return report


def hello_dict(link: Any) -> dict[str, Any]:
    h = link.hello
    if h is None:
        return {}
    caps = [c.name.lower() for c in P.Capability if h.capabilities & c]
    return dict(protocol_version=h.protocol_version, telemetry_schema=h.telemetry_schema, sample_size=h.sample_size,
                capabilities=caps, firmware=h.firmware, git_sha=h.git_sha, build=h.build, slot=h.slot,
                uptime_ms=h.uptime_ms, channel_map=h.channels(), mtu=h.mtu)


# ---------------------------------------------------------------------------
# link commands
# ---------------------------------------------------------------------------
def _token(args: argparse.Namespace, required: bool) -> str | None:
    from .link.wifi import device_token
    try:
        return device_token(args.secrets_file)
    except (ValueError, OSError):
        if required:
            raise LinkError("no robot token: set HOPSCOTCH_API_TOKEN or configure src/network_secrets.h "
                            "(--secrets-file); `hop emulator` uses test-token") from None
        return None


def open_link(args: argparse.Namespace, *, auth: str = "required"):
    """auth: 'required', 'optional' (authenticate when a token exists) or 'none'."""
    from .link.client import RobotLink

    token = None if auth == "none" else _token(args, auth == "required")
    link = RobotLink(args.port, token=token, secrets_file=args.secrets_file)
    try:
        link.connect(authenticate=token is not None, timeout=args.timeout)
    except BaseException:
        link.close()
        raise
    return link


def cmd_link_status(args: argparse.Namespace) -> int:
    with open_link(args, auth="optional") as link:
        status = link.status()
        bridge = link.bridge_status()
        d = status.to_dict()
        data = dict(ok=True, authenticated=link.authenticated, robot=hello_dict(link), bridge=bridge,
                    bridge_info=link.bridge_info, status=d)

        def text() -> str:
            h = link.hello
            motors = "  ".join(f"{m['role']}:{m['id']}{'' if m['flags'] & 1 else '(offline)'}"
                               f"{'*' if m['flags'] & 2 else ''}" for m in d["motors"])
            return "\n".join([
                f"robot   {h.firmware} slot {h.slot}  git {h.git_sha}  build {h.build}  "
                f"proto {h.protocol_version} schema {h.telemetry_schema}  boot {d['boot_health_name']}  "
                f"{'authenticated' if link.authenticated else 'NOT authenticated (status only)'}",
                f"bridge  {(link.bridge_info or {}).get('fw', '?')} {(link.bridge_info or {}).get('version', '')}  "
                f"BLE {bridge.get('state')}  rssi {bridge.get('rssi', '?')}  mtu {bridge.get('mtu', '?')}",
                f"state   {d['balance_state_name']}"
                + (f" posture {d['posture_name']}" + (f" macro {d['macro_name']}" if d['macro_name'] != 'none' else "")
                   if h.capabilities & P.Capability.POSTURE else "")
                + f"  rc {d['rc_source_name']} age {status.rc_age_ms} ms  "
                f"tilt {status.tilt:.1f}  rate {status.rate:.1f}  setpoint {status.setpoint:.1f}  "
                f"{status.voltage:.2f} V {status.current:.2f} A  end_reason {status.end_reason!r}",
                f"flags   {' '.join(d['flag_names']) or '-'}",
                f"motors  {motors}   (* enabled)",
            ])
        emit(args, data, text)
    return 0


def cmd_link_ping(args: argparse.Namespace) -> int:
    with open_link(args, auth="none") as link:
        rtts = []
        for _ in range(args.count):
            rtts.append(link.ping()["rtt_ms"])
            time.sleep(args.interval)
        data = dict(ok=True, rtt_ms=rtts, min_ms=min(rtts), avg_ms=round(sum(rtts) / len(rtts), 3), max_ms=max(rtts))
        emit(args, data, f"ping x{len(rtts)}: min {data['min_ms']} / avg {data['avg_ms']} / max {data['max_ms']} ms")
    return 0


def cmd_link_watch(args: argparse.Namespace) -> int:
    from .link.client import rc_state_dict, run_event_dict
    from .link.record import JsonlRecorder, status_json

    camera = None
    if args.camera is not None:
        from .camera import ProjectCamera
        camera = ProjectCamera().record(None if args.camera == "auto" else args.camera, label="watch",
                                        max_seconds=max(3600.0, (args.seconds or 0) + 60))
    jsonl = args.jsonl
    if camera is not None and jsonl is None:
        jsonl = camera.dir / "telemetry.jsonl"       # `hop camera sync DIR` finds it automatically
    with open_link(args, auth="required") as link:
        if camera is not None:
            camera.start()
            print(f"camera  recording {camera.dir}", file=sys.stderr, flush=True)
        try:
            recorder = JsonlRecorder(link, jsonl).start() if jsonl else None
        except BaseException:
            if camera is not None:
                camera.stop()
            raise
        try:
            link.stream(args.status_hz, args.live)
            end = time.monotonic() + args.seconds if args.seconds else None
            last_sample_print = 0.0
            while end is None or time.monotonic() < end:
                time.sleep(0.05)
                for s in link.statuses.drain():
                    if args.json:
                        print(json.dumps(status_json(s), default=_json_default))
                    else:
                        d = s.to_dict()
                        print(f"status  {d['balance_state_name']:<10} {d['posture_name']:<13} tilt {s.tilt:7.2f}  rate {s.rate:7.2f}  "
                              f"{s.voltage:5.2f} V  rc {d['rc_source_name']} {s.rc_age_ms} ms  "
                              f"[{' '.join(d['flag_names'])}]")
                for e in link.events.drain():
                    d = run_event_dict(e, time.time())
                    print(json.dumps(d) if args.json else f"event   {d['event']} run {d['run_id']} "
                          f"marker {d['marker']} {d['text']!r}")
                for r in link.rc_states.drain():
                    d = rc_state_dict(r)
                    print(json.dumps(dict(kind="rc_state", **d)) if args.json else
                          f"rc      {d['source']} ({d['reason']})")
                samples = link.live.drain()
                if samples and args.json:
                    for s in samples:
                        print(json.dumps(s.to_json(), default=_json_default))
                elif samples and time.monotonic() - last_sample_print >= 1.0:
                    last_sample_print = time.monotonic()
                    d = samples[-1].decode()
                    print(f"live    #{samples[-1].index} t {d.get('t_ms')} ms state {d.get('state')} "
                          f"roll {d.get('roll', 0):.2f}  (+{len(samples)} samples)")
        except KeyboardInterrupt:
            pass
        finally:
            if recorder:
                recorder.stop()
            clock = camera.stop().get("clock", {}) if camera is not None else None
        summary = dict(kind="summary", ok=True, link=link.stats.as_dict(), transport=link.conn.stats.as_dict(),
                       live_queue_dropped=link.live.dropped, jsonl=str(jsonl) if jsonl else None,
                       jsonl_lines=recorder.lines if recorder else 0,
                       camera=None if camera is None else dict(dir=str(camera.dir), clock=clock))
        emit(args, summary, f"summary {json.dumps(summary['link'])}"
             + (f"\nrecorded {summary['jsonl_lines']} lines to {jsonl}" if jsonl else "")
             + (f"\ncamera  {camera.dir} (clock {clock.get('method')}); next: ./hop camera sync {camera.dir}"
                + (f" --jsonl {jsonl}" if jsonl and Path(jsonl).parent != camera.dir else "")
                if camera is not None else ""))
    return 0


def cmd_link_disarm(args: argparse.Namespace) -> int:
    with open_link(args, auth="optional") as link:
        result = link.disarm()
        emit(args, dict(ok=True, text=result.text), f"disarm: {result.text or 'ok'}")
    return 0


def cmd_link_marker(args: argparse.Namespace) -> int:
    with open_link(args) as link:
        link.marker()
        emit(args, dict(ok=True), "marker recorded")
    return 0


def cmd_link_note(args: argparse.Namespace) -> int:
    with open_link(args) as link:
        link.note(args.text)
        emit(args, dict(ok=True, note=args.text), f"note set: {args.text!r}")
    return 0


def _finish_log(args: argparse.Namespace, path: Path, info: dict) -> int:
    from .link import logfile

    data = dict(info, ok=True, path=str(path))
    if args.bundle:
        bundle = logfile.bundle(path)
        data["bundle"] = str(bundle) if bundle else None
        if bundle is None:
            print("note: hoptools.telemetry is not installed; skipped --bundle", file=sys.stderr)
    emit(args, data, f"saved {path}: {info['sample_count']} samples, {info['size']} bytes, crc32 {info['crc32']} "
         f"verified ({info.get('seconds')} s)" + (f"\nbundle {data['bundle']}" if data.get("bundle") else ""))
    return 0


def cmd_link_log(args: argparse.Namespace) -> int:
    with open_link(args) as link:
        path = link.download_log(args.output, progress=None if args.json else progress_bar("log"))
        return _finish_log(args, path, link.last_transfer)


def _ble_ota(args: argparse.Namespace, firmware: Path, manifest: Path | None) -> int:
    with open_link(args) as link:
        report = link.ota(firmware, manifest=manifest, progress=None if args.json else progress_bar("ota"))
        emit(args, dict(ok=True, **report),
             f"installed via BLE: slot {report['old_slot']} -> {report['new_slot']}, {report['bytes']} bytes in "
             f"{report['transfer_seconds']} s ({report['throughput_bytes_per_second']} B/s), "
             f"rewinds {report['rewinds']}, stalls {report['stalls']}; robot back and disarmed")
    return 0


def cmd_link_ota(args: argparse.Namespace) -> int:
    return _ble_ota(args, args.firmware, args.manifest)


def cmd_link_bridge(args: argparse.Namespace) -> int:
    from .link.transport import BridgeConnection

    with BridgeConnection.open(args.port) as conn:
        action = args.action
        if action == "status":
            event = conn.bridge_command({"cmd": "status"}, "status", timeout=args.timeout)
        elif action == "scan":
            event = conn.bridge_command({"cmd": "scan", "seconds": args.seconds}, "scan", timeout=args.seconds + 5)
        elif action == "connect":
            event = conn.bridge_command({"cmd": "connect"}, ("connected", "status"), timeout=args.timeout)
        else:
            try:
                event = conn.bridge_command({"cmd": "disconnect"}, "disconnected", timeout=3)
            except LinkError:
                event = conn.bridge_command({"cmd": "status"}, "status", timeout=args.timeout)
        emit(args, dict(ok=True, event=event), json.dumps(event, indent=2))
    return 0


# ---------------------------------------------------------------------------
# wifi commands
# ---------------------------------------------------------------------------
def _robot_wifi(args: argparse.Namespace, command: list[str]) -> int:
    argv = [sys.executable, str(ROBOT_WIFI), "--host", args.host]
    if args.secrets_file:
        argv += ["--secrets-file", str(args.secrets_file)]
    return subprocess.call(argv + command)


def cmd_wifi_log(args: argparse.Namespace) -> int:
    if args.csv:
        return _robot_wifi(args, ["log"] + (["--output", str(args.output)] if args.output else []))
    from .link import wifi

    path = wifi.download_log_bin(args.host, args.output, secrets_file=args.secrets_file, timeout=args.timeout)
    return _finish_log(args, path, wifi.last_info)


def cmd_wifi_passthrough(args: argparse.Namespace) -> int:
    rest = [a for a in args.rest if a != "--"]
    return _robot_wifi(args, [args.wifi_command] + rest)


# ---------------------------------------------------------------------------
# telemetry, build, ota, emulator
# ---------------------------------------------------------------------------
def run_telemetry(rest: list[str]) -> int:
    if importlib.util.find_spec("hoptools.telemetry") is None:
        print("hoptools.telemetry is not installed in this checkout yet (it is being integrated separately).",
              file=sys.stderr)
        return 2
    return subprocess.call([sys.executable, "-m", "hoptools.telemetry", *rest], cwd=ROOT)


def cmd_telemetry(args: argparse.Namespace) -> int:
    return run_telemetry([a for a in args.rest if a != "--"])


def cmd_build(args: argparse.Namespace) -> int:
    from . import firmware as fw

    log = ""
    built = None
    if not args.package_only:
        started = time.time()
        code, log = fw.run_build(ROOT, args.env)
        if code:
            print(f"build failed (exit {code})", file=sys.stderr)
            return code
        built = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(started))
    package = fw.package_build(args.firmware, env=args.env, build_log=log, built_utc=built)
    manifest = json.loads((package / "manifest.json").read_text())
    emit(args, dict(ok=True, package=str(package), manifest=manifest),
         f"packaged {package}\n  {manifest['application_bytes']} bytes  sha256 {manifest['application_sha256']}\n"
         f"  commit {manifest.get('source_commit')}{' (dirty)' if manifest.get('dirty') else ''}\n"
         f"  deploy: ./hop ota --via ble   (or --via wifi)")
    return 0


def cmd_ota(args: argparse.Namespace) -> int:
    from . import firmware as fw

    firmware, manifest = args.firmware, args.manifest
    if firmware is None:
        package = fw.newest_package()
        if package is None:
            raise LinkError("no packaged build in output/firmware; run `./hop build` or pass FIRMWARE")
        firmware = package / "firmware.bin"
        manifest = manifest or package / "manifest.json"
        print(f"using {firmware}", file=sys.stderr)
    if args.via == "ble":
        return _ble_ota(args, firmware, manifest)
    command = ["ota", str(firmware)] + (["--manifest", str(manifest)] if manifest else [])
    command += ["--upload-profile", args.upload_profile]
    return _robot_wifi(args, command)


def cmd_emulator(args: argparse.Namespace) -> int:
    from .link import emulator

    binary = emulator.build(force=args.rebuild)
    emu = emulator.Emulator(port=args.port, token=args.token, drop_every=args.drop_every, saved_log=args.saved_log,
                            start_disconnected=args.start_disconnected, binary=binary, echo=True)
    def interrupt(*_: object) -> None:
        raise KeyboardInterrupt

    import signal
    signal.signal(signal.SIGTERM, interrupt)   # terminating `hop` must not orphan the emulator
    emu.start()
    print(f"emulator listening: --port {emu.url}\n"
          f"  try: HOPSCOTCH_API_TOKEN={args.token} ./hop link status --port {emu.url}\n"
          "  Ctrl-C to stop", flush=True)
    try:
        return emu.wait()
    except KeyboardInterrupt:
        return 0
    finally:
        emu.stop()


# ---------------------------------------------------------------------------
# parser
# ---------------------------------------------------------------------------
def _link_common() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("link options")
    g.add_argument("--port", help="bridge serial device or socket://host:port (default: $HOPSCOTCH_BRIDGE_PORT, "
                                  "then auto-detect a CP210x/CH9102 Core2)")
    g.add_argument("--secrets-file", type=Path, help="private header with HOPSCOTCH_API_TOKEN (default "
                                                     "src/network_secrets.h; $HOPSCOTCH_API_TOKEN wins)")
    g.add_argument("--timeout", type=float, default=15.0, help="seconds to wait for the bridge/robot (default 15)")
    g.add_argument("--json", action="store_true", help="machine-readable JSON output")
    return common


def _wifi_common() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("wifi options")
    g.add_argument("--host", default="http://hopscotch.local", help="robot base URL (default http://hopscotch.local)")
    g.add_argument("--secrets-file", type=Path, help="private header with HOPSCOTCH_API_TOKEN")
    return common


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="hop", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="group", metavar="{link,wifi,telemetry,build,ota,emulator,camera}")
    common = _link_common()

    link = sub.add_parser("link", help="robot over the Core2 Bluetooth bridge")
    lsub = link.add_subparsers(dest="link_command", metavar="COMMAND", required=True)
    p = lsub.add_parser("status", parents=[common], help="robot identity, state, flags, motors")
    p.set_defaults(func=cmd_link_status)
    p = lsub.add_parser("ping", parents=[common], help="round-trip time through bridge and robot")
    p.add_argument("--count", type=int, default=5)
    p.add_argument("--interval", type=float, default=0.1)
    p.set_defaults(func=cmd_link_ping)
    p = lsub.add_parser("watch", parents=[common], help="stream status, run events and live samples")
    p.add_argument("--live", action="store_true", help="also stream 50 Hz live BalanceSamples during runs")
    p.add_argument("--status-hz", type=int, default=5, help="status rate 0-20 Hz (default 5)")
    p.add_argument("--seconds", type=float, help="stop after N seconds (default: until Ctrl-C)")
    p.add_argument("--jsonl", type=Path, help="record everything (raw samples included) to a new JSONL file")
    p.add_argument("--camera", nargs="?", const="auto", metavar="DIR",
                   help="also record the test-area camera (default dir output/camera/<UTC>Z_watch/, which then "
                        "also receives telemetry.jsonl unless --jsonl is given); see docs/CAMERA.md")
    p.set_defaults(func=cmd_link_watch)
    p = lsub.add_parser("disarm", parents=[common], help="disarm everything and revoke link control")
    p.set_defaults(func=cmd_link_disarm)
    p = lsub.add_parser("marker", parents=[common], help="numbered event marker while balancing")
    p.set_defaults(func=cmd_link_marker)
    p = lsub.add_parser("note", parents=[common], help="test note for the next run (<= 63 bytes)")
    p.add_argument("text")
    p.set_defaults(func=cmd_link_note)
    p = lsub.add_parser("log", parents=[common], help="download and verify the saved run as .bal")
    p.add_argument("--output", type=Path, help="new .bal path (default telemetry_logs/bal_<UTC>Z_ble.bal)")
    p.add_argument("--bundle", action="store_true", help="also write the standard run bundle (hoptools.telemetry)")
    p.set_defaults(func=cmd_link_log)
    p = lsub.add_parser("ota", parents=[common], help="application update over the link, verified by slot flip")
    p.add_argument("firmware", type=Path)
    p.add_argument("--manifest", type=Path, help="verify size and digests against a release manifest")
    p.set_defaults(func=cmd_link_ota)
    p = lsub.add_parser("bridge", parents=[common], help="Core2 bridge commands")
    p.add_argument("action", nargs="?", default="status", choices=("status", "scan", "connect", "disconnect"))
    p.add_argument("--seconds", type=int, default=4, help="scan duration")
    p.set_defaults(func=cmd_link_bridge)

    wcommon = _wifi_common()
    wifi = sub.add_parser("wifi", help="robot over Wi-Fi (scripts/robot_wifi.py plus raw log download)")
    wsub = wifi.add_subparsers(dest="wifi_command", metavar="COMMAND", required=True)
    p = wsub.add_parser("log", parents=[wcommon], help="download the raw saved run (GET /api/log.bin) as .bal")
    p.add_argument("--output", type=Path, help="new .bal path (default telemetry_logs/bal_<UTC>Z_wifi.bal)")
    p.add_argument("--bundle", action="store_true", help="also write the standard run bundle")
    p.add_argument("--csv", action="store_true", help="legacy CSV export via robot_wifi.py log instead")
    p.add_argument("--timeout", type=float, default=120.0)
    p.add_argument("--json", action="store_true")
    p.set_defaults(func=cmd_wifi_log)
    for name, text in (("status", "telemetry JSON"), ("disarm", "disarm over Wi-Fi"),
                       ("reconnect", "ask the robot to reconnect Wi-Fi"), ("ota", "verified Wi-Fi OTA (robot_wifi.py ota)")):
        p = wsub.add_parser(name, parents=[wcommon], help=f"{text} (passthrough)", add_help=name != "ota")
        p.add_argument("rest", nargs=argparse.REMAINDER, help="arguments for scripts/robot_wifi.py")
        p.set_defaults(func=cmd_wifi_passthrough)

    p = sub.add_parser("telemetry", help="python -m hoptools.telemetry passthrough", add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p.set_defaults(func=cmd_telemetry)

    p = sub.add_parser("build", help="./scripts/build.sh, then package output/firmware/<sha>[-dirty]/")
    p.add_argument("--env", default="m5stack-atoms3r",
                   help="PlatformIO environment: m5stack-atoms3r (Bluetooth-only, default) or m5stack-atoms3r-wifi")
    p.add_argument("--package-only", action="store_true", help="package the existing .pio build without building")
    p.add_argument("--firmware", type=Path, help="package this firmware.bin instead of .pio/build/<env>/ (records this checkout's commit)")
    p.add_argument("--json", action="store_true")
    p.set_defaults(func=cmd_build)

    p = sub.add_parser("ota", parents=[common], help="deploy the newest packaged build (or FIRMWARE)")
    p.add_argument("firmware", nargs="?", type=Path)
    p.add_argument("--manifest", type=Path)
    p.add_argument("--via", choices=("ble", "wifi"), default="ble")
    p.add_argument("--host", default="http://hopscotch.local", help="robot URL for --via wifi")
    p.add_argument("--upload-profile", choices=("paced", "fast"), default="paced", help="--via wifi pacing")
    p.set_defaults(func=cmd_ota)

    p = sub.add_parser("camera", help="test-area camera: status, snapshot, record, frames, sync", add_help=False)
    p.add_argument("rest", nargs=argparse.REMAINDER)
    p = sub.add_parser("emulator", help="build and run the native virtual robot + bridge")
    p.add_argument("--port", type=int, default=0, help="TCP port (default: any free port)")
    p.add_argument("--token", default="test-token")
    p.add_argument("--drop-every", type=int, default=0, help="drop every Nth LogData/LiveSample frame")
    p.add_argument("--saved-log", action="store_true", help="start with a saved run")
    p.add_argument("--start-disconnected", action="store_true")
    p.add_argument("--rebuild", action="store_true")
    p.set_defaults(func=cmd_emulator)
    return parser


WIFI_PASSTHROUGH = ("status", "disarm", "reconnect", "ota")


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    # Passthroughs go straight to the wrapped tool so its own options and --help work unchanged.
    if argv[:1] == ["telemetry"]:
        return run_telemetry(argv[1:])
    if argv[:1] == ["camera"]:
        from .camera.cli import main as camera_main
        return camera_main(argv[1:])
    if len(argv) >= 2 and argv[0] == "wifi" and argv[1] in WIFI_PASSTHROUGH:
        known, rest = _wifi_common().parse_known_args(argv[2:])
        return _robot_wifi(known, [argv[1]] + rest)
    parser = build_parser()
    args = parser.parse_args(argv)
    if not hasattr(args, "func"):
        parser.print_help()
        return 2
    try:
        return int(args.func(args) or 0)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except (LinkError, OSError, ValueError, RuntimeError) as exc:
        if getattr(args, "json", False):
            print(json.dumps(dict(ok=False, error=str(exc), type=type(exc).__name__)))
        else:
            print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
